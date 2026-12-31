//    Copyright 2023 Christoph Hellmann Santos
//    Copyright 2023 Vishnuprasad Prachandabhanu
//    Copyright 2014-2022 Authors of ros_canopen
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//

#include "canopen_402_driver/motor.hpp"
using namespace ros2_canopen;

bool Motor402::setTarget(double val)
{
  if (state_handler_.getState() == State402::Operation_Enable)
  {
    std::scoped_lock lock(mode_mutex_);
    return selected_mode_ && selected_mode_->setTarget(val);
  }
  return false;
}
bool Motor402::isModeSupported(uint16_t mode)
{
  return mode != MotorBase::Homing && allocMode(mode);
}

bool Motor402::enterModeAndWait(uint16_t mode)
{
  if (mode == MotorBase::Homing) return false;

  {
    std::scoped_lock lock(mode_mutex_);
    if (selected_mode_ && selected_mode_->mode_id_ == mode)
    {
      // A repeated request must not restart the mode and clear its target.
      // The drive can report a different mode after disable (0x6061).
      return mode_id_ == mode;
    }
  }
  return switchMode(mode);
}

uint16_t Motor402::getMode()
{
  std::scoped_lock lock(mode_mutex_);
  return selected_mode_ ? selected_mode_->mode_id_ : (uint16_t)MotorBase::No_Mode;
}

bool Motor402::isModeSupportedByDevice(uint16_t mode)
{
  if (mode == 0 || mode > 32)
  {
    return false;
  }
  int64_t supported_modes = supported_drive_modes_.load();
  if (supported_modes < 0)
  {
    // Not cached: universal_get_value silently falls back to the EDS value when the SDO upload
    // fails, and that value may differ from the drive's. Drives that never answer can set
    // supported_drive_modes in the bus config instead.
    supported_modes =
      driver->universal_get_value<uint32_t>(get_channel_index(supported_drive_modes_index), 0x0);
  }
  return supported_modes & (1u << (mode - 1));
}
void Motor402::registerMode(uint16_t id, const ModeSharedPtr & m)
{
  std::scoped_lock map_lock(map_mutex_);
  if (m && m->mode_id_ == id) modes_.insert(std::make_pair(id, m));
}

ModeSharedPtr Motor402::allocMode(uint16_t mode)
{
  ModeSharedPtr res;
  if (isModeSupportedByDevice(mode))
  {
    std::scoped_lock map_lock(map_mutex_);
    std::unordered_map<uint16_t, ModeSharedPtr>::iterator it = modes_.find(mode);
    if (it != modes_.end())
    {
      res = it->second;
    }
  }
  return res;
}

bool Motor402::switchMode(uint16_t mode)
{
  if (mode == MotorBase::No_Mode)
  {
    std::scoped_lock lock(mode_mutex_);
    selected_mode_.reset();
    try
    {  // try to set mode (use channel-specific index)
      driver->universal_set_value<int8_t>(get_channel_index(op_mode_index), 0x0, mode);
    }
    catch (...)
    {
    }
    if (enable_diagnostics_.load())
    {
      this->diag_collector_->addf(
        "cia402_mode", "No mode selected: %d (channel %u)", mode, channel_);
    }
    return true;
  }

  ModeSharedPtr next_mode = allocMode(mode);
  if (!next_mode)
  {
    RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Mode is not supported.");
    return false;
  }

  if (!next_mode->start())
  {
    RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Could not  start mode.");
    return false;
  }

  // Read before the handler is reset: a failed read leaves the old mode selected and steerable.
  int8_t current_mode;
  if (!readModeOfOperation(current_mode)) return false;

  ModeSharedPtr previous_mode;
  {  // disable mode handler
    std::scoped_lock lock(mode_mutex_);

    if (mode_id_ == mode && selected_mode_ && selected_mode_->mode_id_ == mode)
    {
      // nothing to do
      return true;
    }

    previous_mode.swap(selected_mode_);
  }

  // The drive runs on in its current mode until 0x6061 shows the new one (halt is optional in
  // csp/csv/cst), and switching_state_ can enable it there: stop the old motion first.
  // An enabled drive in csp keeps its last demand, which already holds the axis
  // (0x607A := 0x6064 would pull it back by the following error); one in cst keeps its
  // torque (0x6071 := 0 would drop a held load).
  const bool keeps_last_demand = state_handler_.getState() == State402::Operation_Enable &&
                                 (current_mode == MotorBase::Cyclic_Synchronous_Position ||
                                  current_mode == MotorBase::Cyclic_Synchronous_Torque);
  if (!keeps_last_demand && !seedModeTarget(current_mode))
  {
    // the drive still has the old target: give the old mode back to its controller
    std::scoped_lock lock(mode_mutex_);
    selected_mode_ = previous_mode;
    return false;
  }
  if (!switchState(switching_state_)) return false;

  // Known limit: on an enabled drive the axis may still brake on the stop target when 0x6064
  // is read for the CSP seed, and CSP then pulls it back by the rest of its stopping distance.
  if (!seedModeTarget(mode)) return false;

  driver->universal_set_value<int8_t>(get_channel_index(op_mode_index), 0x0, mode);

  bool okay = false;

  {  // wait for switch
    std::unique_lock lock(mode_mutex_);

    std::chrono::steady_clock::time_point abstime =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
    if (monitor_mode_)
    {
      while (mode_id_ != mode && mode_cond_.wait_until(lock, abstime) == std::cv_status::no_timeout)
      {
      }
    }
    else
    {
      while (mode_id_ != mode && std::chrono::steady_clock::now() < abstime)
      {
        lock.unlock();  // unlock inside loop
        driver->universal_get_value<int8_t>(get_channel_index(op_mode_display_index), 0x0);  // poll
        std::this_thread::sleep_for(std::chrono::milliseconds(20));  // wait some time
        lock.lock();
      }
    }

    if (mode_id_ == mode)
    {
      selected_mode_ = next_mode;
      okay = true;
      if (enable_diagnostics_.load())
      {
        this->diag_collector_->addf(
          "cia402_mode", "Mode switched to: %d (channel %u)", mode, channel_);
      }
    }
    else
    {
      RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Mode switch timed out.");
      driver->universal_set_value<int8_t>(get_channel_index(op_mode_index), 0x0, mode_id_);
      if (enable_diagnostics_.load())
      {
        this->diag_collector_->addf(
          "cia402_mode", "Mode switch timed out: %d (channel %u)", mode, channel_);
      }
    }
  }

  // A switching_state_ below Operation Enabled, a timed-out switch (0x6060 back to the old
  // mode) or a fault while waiting leaves the drive disabled: hold it before enabling it.
  if (!holdOnEnable()) return false;
  if (!switchState(State402::Operation_Enable)) return false;

  return okay;
}

bool Motor402::readModeOfOperation(int8_t & mode)
{
  // mode_id_ comes from the PDO copy of 0x6061, which holds the EDS default until the first
  // TPDO, or from universal_get_value(), which returns the old value after a failed SDO read.
  try
  {
    if (driver->sync_sdo_read_typed<int8_t>(
          get_channel_index(op_mode_display_index), 0x0, mode,
          std::chrono::duration_cast<std::chrono::milliseconds>(state_switch_timeout_)))
    {
      return true;
    }
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("canopen_402_driver"), "%s", e.what());
  }
  RCLCPP_ERROR(
    rclcpp::get_logger("canopen_402_driver"), "Could not read the mode of operation (channel %u).",
    channel_);
  return false;
}

bool Motor402::seedModeTarget(uint16_t mode)
{
  // A target object that is not in an RPDO is written by SDO. A failed SDO request returns
  // false or throws, depending on where it fails: both leave the old target on the drive.
  bool seeded = true;
  try
  {
    switch (mode)
    {
      case MotorBase::Cyclic_Synchronous_Position:
      {
        // The PDO copy of 0x6064 holds the EDS default until the first TPDO, and
        // universal_get_value() returns it after a failed SDO read: ask the drive.
        int32_t position;
        seeded = driver->sync_sdo_read_typed<int32_t>(
                   get_channel_index(0x6064), 0x0, position,
                   std::chrono::duration_cast<std::chrono::milliseconds>(state_switch_timeout_)) &&
                 driver->universal_set_value<int32_t>(get_channel_index(0x607A), 0x0, position);
        break;
      }
      case MotorBase::Profiled_Velocity:
      case MotorBase::Cyclic_Synchronous_Velocity:
        seeded = driver->universal_set_value<int32_t>(get_channel_index(0x60FF), 0x0, 0);
        break;
      case MotorBase::Profiled_Torque:
      case MotorBase::Cyclic_Synchronous_Torque:
        seeded = driver->universal_set_value<int16_t>(get_channel_index(0x6071), 0x0, 0);
        break;
      default:  // the other modes need a new target or a trigger bit to move
        break;
    }
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("canopen_402_driver"), "%s", e.what());
    seeded = false;
  }
  if (!seeded)
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("canopen_402_driver"),
      "Could not seed the target that holds the motor in mode %d (channel %u).", mode, channel_);
  }
  return seeded;
}

bool Motor402::holdOnEnable()
{
  // Already enabled: nothing is switched on, and a new target would jolt a running axis.
  if (state_handler_.getState() == State402::Operation_Enable) return true;
  {
    std::scoped_lock lock(mode_mutex_);
    // the selected mode would write its last target as soon as the drive is enabled
    if (selected_mode_) selected_mode_->start();
  }
  // the drive enables in the mode it reports, which mode_id_ may not know yet
  int8_t mode;
  return readModeOfOperation(mode) && seedModeTarget(mode);
}

bool Motor402::switchState(const State402::InternalState & target)
{
  std::chrono::steady_clock::time_point abstime =
    std::chrono::steady_clock::now() + state_switch_timeout_;
  State402::InternalState state = state_handler_.getState();
  target_state_ = target;
  while (state != target_state_)
  {
    std::unique_lock lock(cw_mutex_);
    State402::InternalState next = State402::Unknown;
    bool success = Command402::setTransition(control_word_, state, target_state_, &next);
    if (!success)
    {
      RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Could not set transition.");
      return false;
    }
    else if (enable_diagnostics_.load() && success)
    {
      this->diag_collector_->addf("cia402_state", "State switched to: %d", next);
    }
    // Transition 15 needs a rising edge on the fault reset bit, which an earlier failed reset
    // can have left set: clear it for one write (handleWrite) before setting it.
    if (state == State402::Fault)
    {
      start_fault_reset_ = true;
    }
    lock.unlock();
    if (state != next && !state_handler_.waitForNewState(abstime, state))
    {
      RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Transition timed out.");
      if (enable_diagnostics_.load())
      {
        this->diag_collector_->addf(
          "cia402_state", "State transition timed out: %d -> %d", state, next);
      }
      return false;
    }
  }
  return state == target;
}

bool Motor402::readState()
{
  uint16_t old_sw,
    sw = driver->universal_get_value<uint16_t>(
      get_channel_index(status_word_entry_index), 0x0);  // TODO: added error handling
  old_sw = status_word_.exchange(sw);

  state_handler_.read(sw);

  std::unique_lock lock(mode_mutex_);
  uint16_t new_mode;
  new_mode = driver->universal_get_value<int8_t>(get_channel_index(op_mode_display_index), 0x0);
  // RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Mode %hhi",new_mode);

  if (selected_mode_ && selected_mode_->mode_id_ == new_mode)
  {
    if (!selected_mode_->read(sw))
    {
      RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Mode handler has error.");
    }
  }
  if (new_mode != mode_id_)
  {
    mode_id_ = new_mode;
    mode_cond_.notify_all();
  }
  // Called every period: log a mismatch only when it starts or either mode changes.
  std::optional<std::pair<uint16_t, uint16_t>> mismatch;
  if (selected_mode_ && selected_mode_->mode_id_ != new_mode)
  {
    mismatch.emplace(selected_mode_->mode_id_, new_mode);
  }
  if (mismatch && mismatch != logged_mode_mismatch_)
  {
    RCLCPP_WARN(
      rclcpp::get_logger("canopen_402_driver"),
      "Mode does not match (channel %u): selected %u, drive reports %d.", channel_, mismatch->first,
      static_cast<int8_t>(mismatch->second));
  }
  logged_mode_mismatch_ = mismatch;
  if (sw & (1 << State402::SW_Internal_limit))
  {
    if (old_sw & (1 << State402::SW_Internal_limit))
    {
      RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Internal limit active");
    }
    else
    {
      RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Internal limit active");
    }
  }

  return true;
}
void Motor402::handleRead() { readState(); }
void Motor402::handleWrite()
{
  std::scoped_lock lock(cw_mutex_);
  control_word_ |= (1 << Command402::CW_Halt);
  if (state_handler_.getState() == State402::Operation_Enable)
  {
    std::scoped_lock lock(mode_mutex_);
    Mode::OpModeAccesser cwa(control_word_);
    bool okay = false;
    if (selected_mode_ && selected_mode_->mode_id_ == mode_id_)
    {
      okay = selected_mode_->write(cwa);
    }
    else
    {
      cwa = 0;
    }
    if (okay || release_halt_without_target_)
    {
      control_word_ &= ~(1 << Command402::CW_Halt);
    }
  }
  if (start_fault_reset_.exchange(false))
  {
    RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Fault reset (channel %u)", channel_);
    this->driver->universal_set_value<uint16_t>(
      get_channel_index(control_word_entry_index), 0x0,
      control_word_ & ~(1 << Command402::CW_Fault_Reset));
  }
  else
  {
    // RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Control Word %s",
    // std::bitset<16>{control_word_}.to_string());
    this->driver->universal_set_value<uint16_t>(
      get_channel_index(control_word_entry_index), 0x0, control_word_);
  }
}
void Motor402::handleDiag()
{
  uint16_t sw = status_word_;
  State402::InternalState state = state_handler_.getState();

  switch (state)
  {
    case State402::Not_Ready_To_Switch_On:
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN, "Not ready to switch on");
      break;
    case State402::Switch_On_Disabled:
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN, "Switch on disabled");
      break;
    case State402::Ready_To_Switch_On:
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::OK, "Ready to switch on");
      break;
    case State402::Switched_On:
      // std::cout << "Motor operation is not enabled" << std::endl;
      this->diag_collector_->summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Switched on");
      break;
    case State402::Operation_Enable:
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::OK, "Operation enabled");
      break;
    case State402::Quick_Stop_Active:
      // std::cout << "Quick stop is active" << std::endl;
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN, "Quick stop active");
      break;
    case State402::Fault:
      this->diag_collector_->summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Fault");
      break;
    case State402::Fault_Reaction_Active:
      // std::cout << "Motor has fault" << std::endl;
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Fault reaction active");
      break;
    case State402::Unknown:
      // std::cout << "State is unknown" << std::endl;
      this->diag_collector_->summary(
        diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Unknown state");
      break;
  }

  if (sw & (1 << State402::SW_Warning))
  {
    // std::cout << "Warning bit is set" << std::endl;
    this->diag_collector_->summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, "Warning bit is set");
  }
  if (sw & (1 << State402::SW_Internal_limit))
  {
    // std::cout << "Internal limit active" << std::endl;
    this->diag_collector_->summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, "Internal limit active");
  }
}

bool Motor402::handleInit()
{
  for (std::unordered_map<uint16_t, AllocFuncType>::iterator it = mode_allocators_.begin();
       it != mode_allocators_.end(); ++it)
  {
    (it->second)();
  }
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Init: Read State");
  if (!readState())
  {
    std::cout << "Could not read motor state" << std::endl;
    return false;
  }
  {
    std::scoped_lock lock(cw_mutex_);
    control_word_ = 0;
    start_fault_reset_ = true;
  }
  // The drive enables in the mode it was left in (e.g. CSP before a motor power cut)
  // before homing switches the mode: it must hold, not go back to the last target.
  if (!holdOnEnable()) return false;
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Init: Enable");
  if (!switchState(State402::Operation_Enable))
  {
    std::cout << "Could not enable motor" << std::endl;
    return false;
  }

  ModeSharedPtr m = allocMode(MotorBase::Homing);
  if (!m)
  {
    std::cout << "Homeing mode not supported" << std::endl;
    return true;  // homing not supported
  }

  HomingMode * homing = dynamic_cast<HomingMode *>(m.get());

  if (!homing)
  {
    std::cout << "Homing mode has incorrect handler" << std::endl;
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Init: Switch to homing");
  if (!switchMode(MotorBase::Homing))
  {
    std::cout << "Could not enter homing mode" << std::endl;
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Init: Execute homing");
  if (!homing->executeHoming())
  {
    std::cout << "Homing failed" << std::endl;
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Init: Switch no mode");
  if (!switchMode(MotorBase::No_Mode))
  {
    std::cout << "Could not enter no mode" << std::endl;
    return false;
  }
  return true;
}
bool Motor402::handleShutdown()
{
  switchMode(MotorBase::No_Mode);
  return switchState(State402::Switch_On_Disabled);
}
bool Motor402::handleHalt()
{
  State402::InternalState state = state_handler_.getState();
  std::scoped_lock lock(cw_mutex_);

  // do not demand quickstop in case of fault
  if (state == State402::Fault_Reaction_Active || state == State402::Fault) return false;

  if (state != State402::Operation_Enable)
  {
    target_state_ = state;
  }
  else
  {
    target_state_ = State402::Quick_Stop_Active;
    if (!Command402::setTransition(control_word_, state, State402::Quick_Stop_Active, 0))
    {
      std::cout << "Could not quick stop" << std::endl;
      return false;
    }
  }
  return true;
}
bool Motor402::handleRecover()
{
  start_fault_reset_ = true;
  {
    std::scoped_lock lock(mode_mutex_);
    if (selected_mode_ && !selected_mode_->start())
    {
      std::cout << "Could not restart mode." << std::endl;
      return false;
    }
  }
  if (!holdOnEnable()) return false;
  if (!switchState(State402::Operation_Enable))
  {
    std::cout << "Could not enable motor" << std::endl;
    return false;
  }
  return true;
}
bool Motor402::handleEnable()
{
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Enable: Read State");
  if (!readState())
  {
    std::cout << "Could not read motor state" << std::endl;
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Enable");
  if (!holdOnEnable()) return false;
  if (!switchState(State402::Operation_Enable))
  {
    std::cout << "Could not enable motor" << std::endl;
    return false;
  }
  return true;
}

bool Motor402::handleDisable()
{
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Disable: Read State");
  if (!readState())
  {
    std::cout << "Could not read motor state" << std::endl;
    return false;
  }
  const State402::InternalState state = state_handler_.getState();
  // Below Switched On the power stage is already off: stay there instead of switching it on.
  if (state == State402::Switch_On_Disabled || state == State402::Ready_To_Switch_On)
  {
    RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Disable: already disabled");
    // The controlword is a level: drop a switch on left by a failed enable, or the drive
    // executes it later (transition 3).
    std::scoped_lock lock(cw_mutex_);
    control_word_ &= ~((1 << Command402::CW_Switch_On) | (1 << Command402::CW_Enable_Operation));
    return true;
  }
  if (state == State402::Quick_Stop_Active)
  {
    // Quick Stop Active has no transition to Switched On; disable voltage (transition 12)
    // leads to Switch On Disabled. It would cut a running quick-stop ramp, so wait until
    // the drive reports standstill (target reached) first, or leaves the state on its own
    // (quick stop option codes 0..4). Target reached can still be set from the time before the
    // stop (profile velocity at constant speed), so the axis must also stand still.
    const auto deadline = std::chrono::steady_clock::now() + state_switch_timeout_;
    const auto read_velocity = [this](int32_t & velocity)
    {
      const uint16_t index = get_channel_index(0x606C);
      // Not get_speed(): it returns the local copy, often 0, when the SDO upload fails.
      if (!driver->is_tpdo_mapped(index, 0))
      {
        return driver->sync_sdo_read_typed<int32_t>(index, 0, velocity, state_switch_timeout_);
      }
      velocity = driver->universal_get_value<int32_t>(index, 0);
      return true;
    };
    int32_t first_velocity = 0;
    const bool readable = read_velocity(first_velocity);
    while (state_handler_.getState() == State402::Quick_Stop_Active)
    {
      if (status_word_ & (1 << State402::SW_Target_reached))
      {
        if (!readable)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("canopen_402_driver"),
            "Disable: cannot read the velocity (0x606C), standstill not confirmed");
          return false;
        }
        // Zero or a changed sign needs no threshold in the drive's velocity units.
        int32_t velocity = 0;
        if (read_velocity(velocity))
        {
          if (first_velocity == 0) first_velocity = velocity;
          if (velocity == 0 || (velocity < 0) != (first_velocity < 0)) break;
        }
      }
      if (std::chrono::steady_clock::now() > deadline)
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("canopen_402_driver"), "Disable: quick stop did not reach standstill");
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const State402::InternalState now = state_handler_.getState();
    if (now == State402::Switch_On_Disabled) return true;
    // A fault during the quick stop: disable must not reset it (transition 15), ~/recover does.
    if (now != State402::Quick_Stop_Active)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("canopen_402_driver"), "Disable: quick stop ended in %d", now);
      return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Disable: quick stop -> voltage off");
    if (!switchState(State402::Switch_On_Disabled))
    {
      std::cout << "Could not disable motor" << std::endl;
      return false;
    }
    return true;
  }
  RCLCPP_INFO(rclcpp::get_logger("canopen_402_driver"), "Disable");
  if (!switchState(State402::Switched_On))
  {
    std::cout << "Could not disable motor" << std::endl;
    return false;
  }
  return true;
}
