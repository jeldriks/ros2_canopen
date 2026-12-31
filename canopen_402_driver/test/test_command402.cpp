//    Copyright 2026 ros2_canopen contributors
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
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <set>
#include <thread>
#include <utility>
#include <vector>

#include <lely/coapp/slave.hpp>
#include <lely/ev/fiber_exec.hpp>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>

#include "canopen_402_driver/command.hpp"
#include "canopen_402_driver/default_homing_mode.hpp"
#include "canopen_402_driver/motor.hpp"
#include "gtest/gtest.h"

using ros2_canopen::Command402;
using S = ros2_canopen::State402;
using ros2_canopen::MotorBase;

namespace
{
bool bit(uint16_t cw, int b) { return (cw >> b) & 1U; }

// Drive side of the CiA 402 power drive system FSA (IEC 61800-7-201), written from the
// controlword command table, independent of Command402's transition table.
S::InternalState drive_reacts(S::InternalState state, uint16_t previous_cw, uint16_t cw)
{
  switch (state)
  {
    case S::Start:
      return S::Not_Ready_To_Switch_On;
    case S::Not_Ready_To_Switch_On:
      return S::Switch_On_Disabled;
    case S::Fault_Reaction_Active:
      return S::Fault;
    case S::Fault:
      // Transition 15 needs a rising edge on the fault reset bit.
      return !bit(previous_cw, Command402::CW_Fault_Reset) && bit(cw, Command402::CW_Fault_Reset)
               ? S::Switch_On_Disabled
               : S::Fault;
    default:
      break;
  }
  if (bit(cw, Command402::CW_Fault_Reset)) return state;  // no command outside Fault

  enum Cmd
  {
    DisableVoltage,
    QuickStop,
    Shutdown,
    SwitchOn,  // also "disable operation"
    EnableOperation
  };
  Cmd cmd = !bit(cw, Command402::CW_Enable_Voltage)     ? DisableVoltage
            : !bit(cw, Command402::CW_Quick_Stop)       ? QuickStop
            : !bit(cw, Command402::CW_Switch_On)        ? Shutdown
            : !bit(cw, Command402::CW_Enable_Operation) ? SwitchOn
                                                        : EnableOperation;
  switch (state)
  {
    case S::Switch_On_Disabled:
      return cmd == Shutdown ? S::Ready_To_Switch_On : state;
    case S::Ready_To_Switch_On:
      if (cmd == DisableVoltage || cmd == QuickStop) return S::Switch_On_Disabled;
      return cmd == SwitchOn ? S::Switched_On : state;
    case S::Switched_On:
      if (cmd == DisableVoltage || cmd == QuickStop) return S::Switch_On_Disabled;
      if (cmd == Shutdown) return S::Ready_To_Switch_On;
      return cmd == EnableOperation ? S::Operation_Enable : state;
    case S::Operation_Enable:
      if (cmd == DisableVoltage) return S::Switch_On_Disabled;
      if (cmd == QuickStop) return S::Quick_Stop_Active;
      if (cmd == Shutdown) return S::Ready_To_Switch_On;
      return cmd == SwitchOn ? S::Switched_On : state;
    case S::Quick_Stop_Active:
      if (cmd == DisableVoltage) return S::Switch_On_Disabled;
      return cmd == EnableOperation ? S::Operation_Enable : state;
    default:
      return state;
  }
}

const std::vector<S::InternalState> kAllStates = {
  S::Start,       S::Not_Ready_To_Switch_On, S::Switch_On_Disabled, S::Ready_To_Switch_On,
  S::Switched_On, S::Operation_Enable,       S::Quick_Stop_Active,  S::Fault_Reaction_Active,
  S::Fault};

// Drives the model from `from` to `target`, checking that each hop Command402 announces is the
// state a compliant drive actually enters. Stale controlword bits from earlier commands must not
// matter (fault reset kept low so the reset edge is possible, as Motor402 ensures).
void expect_reaches(S::InternalState from, S::InternalState target)
{
  for (uint16_t initial_cw : {uint16_t{0x0000}, uint16_t{0x017F}})
  {
    SCOPED_TRACE(
      ::testing::Message() << "from " << from << " to " << target << " cw 0x" << std::hex
                           << initial_cw);
    S::InternalState state = from;
    uint16_t cw = initial_cw;
    for (int step = 0; step < 8 && state != target; ++step)
    {
      S::InternalState next = S::Unknown;
      uint16_t previous_cw = cw;
      ASSERT_TRUE(Command402::setTransition(cw, state, target, &next));
      state = drive_reacts(state, previous_cw, cw);
      ASSERT_EQ(state, next);
    }
    EXPECT_EQ(state, target);
  }
}
}  // namespace

// Enabling (init, enable, recover) works from every state, including a fault reset.
TEST(Command402, EnablesFromEveryState)
{
  for (auto from : kAllStates) expect_reaches(from, S::Operation_Enable);
}

// shutdown/disable/mode switches (targets below Operation Enabled) only take a single direct
// transition. Walking several steps to get there would energize a drive that is off, cut the
// braking of a running quick stop (transition 12) or reset a fault on the way, so those requests
// must fail and leave the controlword alone. Fault -> Switch On Disabled is the direct fault
// reset (transition 15) that shutdown uses.
TEST(Command402, ReachesLowerTargetsOnlyInOneDirectStep)
{
  const std::set<std::pair<S::InternalState, S::InternalState>> allowed = {
    {S::Not_Ready_To_Switch_On, S::Switch_On_Disabled},
    {S::Ready_To_Switch_On, S::Switch_On_Disabled},
    {S::Switched_On, S::Switch_On_Disabled},
    {S::Operation_Enable, S::Switch_On_Disabled},
    {S::Quick_Stop_Active, S::Switch_On_Disabled},
    {S::Fault, S::Switch_On_Disabled},
    {S::Switch_On_Disabled, S::Ready_To_Switch_On},
    {S::Switched_On, S::Ready_To_Switch_On},
    {S::Operation_Enable, S::Ready_To_Switch_On},
    {S::Ready_To_Switch_On, S::Switched_On},
    {S::Operation_Enable, S::Switched_On},
  };
  for (auto from : kAllStates)
  {
    for (auto to : {S::Switch_On_Disabled, S::Ready_To_Switch_On, S::Switched_On})
    {
      if (from == to) continue;
      SCOPED_TRACE(::testing::Message() << "from " << from << " to " << to);
      uint16_t cw = 0x0000;
      S::InternalState next = S::Unknown;
      if (allowed.count({from, to}))
      {
        ASSERT_TRUE(Command402::setTransition(cw, from, to, &next));
        EXPECT_EQ(next, to);
        EXPECT_EQ(drive_reacts(from, 0x0000, cw), to);
      }
      else
      {
        EXPECT_FALSE(Command402::setTransition(cw, from, to, &next));
        EXPECT_EQ(cw, 0x0000);
      }
    }
  }
}

// States the drive enters on its own are no command targets; they must not walk the enabling
// path (e.g. a misconfigured switching_state).
TEST(Command402, RejectsNonCommandableTargets)
{
  for (auto to : {S::Unknown, S::Not_Ready_To_Switch_On, S::Fault_Reaction_Active, S::Fault})
  {
    uint16_t cw = 0x0006;
    S::InternalState next = S::Unknown;
    EXPECT_FALSE(Command402::setTransition(cw, S::Switch_On_Disabled, to, &next)) << to;
    EXPECT_EQ(cw, 0x0006);
  }
}

TEST(Command402, QuickStopFromOperationEnabled)
{
  uint16_t cw = 0x000F;
  ASSERT_TRUE(Command402::setTransition(cw, S::Operation_Enable, S::Quick_Stop_Active, nullptr));
  EXPECT_EQ(drive_reacts(S::Operation_Enable, 0x000F, cw), S::Quick_Stop_Active);
}

TEST(Command402, RejectsQuickStopWithoutDirectTransition)
{
  uint16_t cw = 0;
  S::InternalState next = S::Unknown;
  EXPECT_FALSE(Command402::setTransition(cw, S::Switch_On_Disabled, S::Quick_Stop_Active, &next));
}

namespace
{
uint16_t statusword(S::InternalState state)
{
  switch (state)
  {
    case S::Switch_On_Disabled:
      return 0x0040;
    case S::Ready_To_Switch_On:
      return 0x0021;
    case S::Switched_On:
      return 0x0023;
    case S::Operation_Enable:
      return 0x0027;
    case S::Quick_Stop_Active:
      return 0x0007;
    case S::Fault_Reaction_Active:
      return 0x000F;
    case S::Fault:
      return 0x0008;
    default:
      return 0x0000;  // Not Ready To Switch On
  }
}

// The drive's PDOs: the controlword Motor402 wrote and the statusword it reads next.
struct DriveBridge : ros2_canopen::LelyDriverBridge
{
  using ros2_canopen::LelyDriverBridge::LelyDriverBridge;

  uint16_t controlword()
  {
    std::scoped_lock lock(dictionary_mutex_);
    return dictionary_->getVal<CO_DEFTYPE_UNSIGNED16>(0x6040, 0);
  }

  void set_statusword(uint16_t sw)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<uint16_t>(0x6041, 0, sw);
  }

  void set_supported_drive_modes(uint32_t modes)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<uint32_t>(0x6502, 0, modes);
  }

  void set_mode_display(int8_t mode)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<int8_t>(0x6061, 0, mode);
  }

  int32_t position_target()
  {
    std::scoped_lock lock(dictionary_mutex_);
    return dictionary_->getVal<CO_DEFTYPE_INTEGER32>(0x607A, 0);
  }

  void set_position_target(int32_t target)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<int32_t>(0x607A, 0, target);
  }
};

// The drive's SDO server.
struct Drive : lely::canopen::BasicSlave
{
  using lely::canopen::BasicSlave::BasicSlave;
  using lely::canopen::BasicSlave::OnRead;
  using lely::canopen::BasicSlave::OnWrite;
};

struct TestMode : ros2_canopen::Mode
{
  using ros2_canopen::Mode::Mode;
  bool start() override { return true; }
  bool read(const uint16_t &) override { return true; }
  bool write(OpModeAccesser &) override { return true; }
};

// Motor402 on a master with a virtual CAN bus; the test plays the drive with drive_reacts().
// The drive's SDO server is a Lely slave on the same bus. It answers 0x6061 and 0x6064 with
// mode_ and position_ (its PDOs are never sent, so the master's copies keep their values).
class Motor402Drive : public ::testing::Test
{
protected:
  lely::io::IoGuard io_guard_;
  lely::io::Context ctx_;
  lely::io::Poll poll_{ctx_};
  lely::ev::Loop loop_{poll_.get_poll()};
  lely::ev::Executor exec_{loop_.get_executor()};
  lely::io::Timer timer_{poll_, exec_, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl_{timer_.get_clock()};
  lely::io::VirtualCanChannel chan_{ctx_, exec_};
  lely::io::Timer drive_timer_{poll_, exec_, CLOCK_MONOTONIC};
  lely::io::VirtualCanChannel drive_chan_{ctx_, exec_};
  std::unique_ptr<lely::canopen::AsyncMaster> master_;
  std::unique_ptr<Drive> drive_;
  std::thread loop_thread_;
  std::shared_ptr<DriveBridge> bridge_;
  std::shared_ptr<ros2_canopen::Motor402> motor_;
  S::InternalState state_ = S::Switch_On_Disabled;
  uint16_t previous_cw_ = 0;
  uint16_t sw_flags_ = 0;                   // extra statusword bits, e.g. target reached
  std::vector<uint16_t> cws_;               // every controlword run() saw
  std::vector<int32_t> targets_at_enable_;  // 0x607A copy at each Enable Operation from Switched On
  std::atomic<int8_t> mode_{0};             // 0x6061 by SDO; a 0x6060 download sets it
  std::atomic<bool> mode_written_{false};   // the next cycle shows mode_ in the PDO copy
  std::atomic<int32_t> position_{0};        // 0x6064 by SDO
  std::atomic<int32_t> sag_{0};             // the axis moves this far during a mode change
  std::atomic<int32_t> velocity_{0};        // last 0x60FF download
  std::atomic<bool> refuse_position_reads_{false};
  std::atomic<bool> refuse_velocity_writes_{false};
  std::atomic<int8_t> homing_method_{35};    // 0x6098 by SDO
  std::atomic<uint16_t> sdo_statusword_{0};  // 0x6041 by SDO
  bool gone_{false};                         // no PDO from the drive: the copies stay
  // Each cycle of run(): the controlword and the state the drive goes to
  std::function<void(uint16_t, S::InternalState &)> on_cycle_;

  void SetUp() override
  {
    chan_.open(ctrl_);
    drive_chan_.open(ctrl_);
    master_ =
      std::make_unique<lely::canopen::AsyncMaster>(timer_, chan_, MOTOR402_MASTER_DCF, "", 1);
    drive_ = std::make_unique<Drive>(drive_timer_, drive_chan_, MOTOR402_DRIVE_EDS, "", 2);
    const std::error_code refused = lely::canopen::SdoErrc::DATA_DEV;
    drive_->OnRead<int8_t>(
      0x6061, 0,
      [this](uint16_t, uint8_t, int8_t & v)
      {
        v = mode_;
        return std::error_code();
      });
    drive_->OnRead<int8_t>(
      0x6098, 0,
      [this](uint16_t, uint8_t, int8_t & v)
      {
        v = homing_method_;
        return std::error_code();
      });
    drive_->OnRead<uint16_t>(
      0x6041, 0,
      [this](uint16_t, uint8_t, uint16_t & v)
      {
        v = sdo_statusword_;
        return std::error_code();
      });
    drive_->OnRead<int32_t>(
      0x6064, 0,
      [this, refused](uint16_t, uint8_t, int32_t & v)
      {
        if (refuse_position_reads_) return refused;
        v = position_;
        return std::error_code();
      });
    drive_->OnWrite<int8_t>(
      0x6060, 0,
      [this](uint16_t, uint8_t, int8_t & v, int8_t)
      {
        mode_ = v;
        mode_written_ = true;
        position_ += sag_;
        return std::error_code();
      });
    drive_->OnWrite<int32_t>(
      0x60FF, 0,
      [this, refused](uint16_t, uint8_t, int32_t & v, int32_t)
      {
        if (refuse_velocity_writes_) return refused;
        velocity_ = v;
        return std::error_code();
      });
    drive_->Reset();
    loop_thread_ = std::thread(
      [this]
      {
        lely::ev::FiberThread fiber_thread;
        std::error_code ec;
        loop_.run(ec);
      });
    on_loop(
      [this]
      {
        bridge_ = std::make_shared<DriveBridge>(
          exec_, *master_, 2, "drive", MOTOR402_DRIVE_EDS, "", std::chrono::seconds(1),
          std::chrono::seconds(1));
        master_->Reset();
      });
    ASSERT_TRUE(bridge_->wait_for_boot());
    motor_ = std::make_shared<ros2_canopen::Motor402>(bridge_, S::Operation_Enable, 0);
    motor_->set_diagnostic_status_msgs(nullptr, false);
    set_state(S::Switch_On_Disabled);
  }

  void TearDown() override
  {
    motor_.reset();
    on_loop([this] { bridge_.reset(); });
    // Before the loop stops: their destructors wait for tasks that run there.
    master_.reset();
    drive_.reset();
    loop_.stop();
    loop_thread_.join();
  }

  // The bridge is a FiberDriver: its fiber executor belongs to the thread that runs the loop.
  void on_loop(const std::function<void()> & f)
  {
    std::promise<void> done;
    exec_.post(
      [&]
      {
        f();
        done.set_value();
      });
    done.get_future().wait();
  }

  void set_state(S::InternalState state)
  {
    if (!gone_)
    {
      if (mode_written_.exchange(false)) bridge_->set_mode_display(mode_);
      state_ = state;
      sdo_statusword_ = statusword(state) | sw_flags_;
      bridge_->set_statusword(sdo_statusword_);
    }
    motor_->handleRead();
  }

  // The drive reports this mode, by SDO and in the PDO copy.
  void set_mode(int8_t mode)
  {
    mode_ = mode;
    bridge_->set_mode_display(mode);
  }

  // Modes 8 (csp) and 9 (csv) with handlers that write nothing.
  void register_test_modes()
  {
    bridge_->set_supported_drive_modes(0xFFFFFFFF);
    for (uint16_t mode : {8, 9}) motor_->registerMode<TestMode>(mode, mode);
  }

  // Homing mode of a drive that was homed before: it shows "attained" and "reached" all the time.
  static constexpr uint16_t START_BIT = 1U << Command402::CW_Operation_mode_specific0;
  static constexpr uint16_t HOMED =
    (1U << S::SW_Target_reached) | (1U << S::SW_Operation_mode_specific0);
  void register_homing(int8_t method)
  {
    homing_method_ = method;
    sw_flags_ = HOMED;
    bridge_->set_supported_drive_modes(0xFFFFFFFF);
    motor_->registerMode<ros2_canopen::DefaultHomingMode>(MotorBase::Homing, bridge_, 1);
  }

  // Runs `request` while the drive reacts to every controlword write, one PDO cycle per
  // iteration as the driver's poll timer does. With `fault_returns`, the first fault reset is
  // accepted but the fault comes back within that cycle: the drive reports Fault Reaction
  // Active, then Fault, and Motor402 still has the fault reset bit set.
  bool run(const std::function<bool()> & request, bool fault_returns = false)
  {
    auto result = std::async(std::launch::async, request);
    while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      motor_->handleWrite();
      uint16_t cw = bridge_->controlword();
      cws_.push_back(cw);
      if (state_ == S::Switched_On && (cw & 0x008F) == 0x000F)
      {
        targets_at_enable_.push_back(bridge_->position_target());
      }
      S::InternalState next = drive_reacts(state_, previous_cw_, cw);
      if (fault_returns && state_ == S::Fault && next == S::Switch_On_Disabled)
      {
        fault_returns = false;
        next = S::Fault_Reaction_Active;
      }
      if (on_cycle_) on_cycle_(cw, next);
      previous_cw_ = cw;
      set_state(next);
    }
    EXPECT_FALSE(fault_returns) << "the drive never got a fault reset";
    return result.get();
  }

  // init of a homed drive with method 35; at_start is what happens when it gets the start bit.
  // Once per test: a failed homing leaves the drive in another state than the next one needs.
  bool home(const std::function<void(S::InternalState &)> & at_start)
  {
    register_homing(35);
    bool started = false;
    on_cycle_ = [&](uint16_t cw, S::InternalState & next)
    {
      if (started || !(cw & START_BIT)) return;
      started = true;
      at_start(next);
    };
    const bool homed = run([this] { return motor_->handleInit(); });
    on_cycle_ = nullptr;
    EXPECT_TRUE(started) << "the drive never got the start bit";
    return homed;
  }

  // No controlword commanded Enable Operation (transitions 4 and 16).
  void expect_no_enable_operation()
  {
    for (uint16_t cw : cws_) EXPECT_NE(cw & 0x008F, 0x000F) << std::hex << cw;
  }

  // One PDO cycle for requests that return at once (halt only sets the controlword).
  void cycle()
  {
    motor_->handleWrite();
    uint16_t cw = bridge_->controlword();
    S::InternalState next = drive_reacts(state_, previous_cw_, cw);
    previous_cw_ = cw;
    set_state(next);
  }
};
}  // namespace

// Transition 15 (Fault -> Switch On Disabled) needs a new rising edge on the fault reset bit for
// every reset, also when the bit is still set from the previous attempt.
TEST_F(Motor402Drive, EnableResetsAFaultThatReturnsAfterTheReset)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Fault);
  EXPECT_TRUE(run([this] { return motor_->handleEnable(); }, true));
  EXPECT_EQ(state_, S::Operation_Enable);
}

TEST_F(Motor402Drive, RecoverResetsAFaultThatReturnsAfterTheReset)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Fault);
  EXPECT_TRUE(run([this] { return motor_->handleRecover(); }, true));
  EXPECT_EQ(state_, S::Operation_Enable);
}

// 0x6502 has one bit per mode 1..32: other mode numbers are not supported, even with every
// bit set (and must not become a negative or too large shift count).
TEST_F(Motor402Drive, RejectsModesWithoutSupportedDriveModesBit)
{
  bridge_->set_supported_drive_modes(0xFFFFFFFF);
  for (uint16_t mode : {1, 0, 33}) motor_->registerMode<TestMode>(mode, mode);
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  EXPECT_TRUE(motor_->isModeSupported(1));
  for (uint16_t mode : {0, 33}) EXPECT_FALSE(motor_->isModeSupported(mode)) << mode;
}

// Quick Stop Active has no transition to Switched On. Once the quick stop reached standstill,
// disable switches the voltage off (transition 12) instead of failing.
TEST_F(Motor402Drive, DisableFromQuickStopSwitchesVoltageOffAtStandstill)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  sw_flags_ = 1 << S::SW_Target_reached;
  set_state(state_);
  EXPECT_TRUE(run([this] { return motor_->handleDisable(); }));
  EXPECT_EQ(state_, S::Switch_On_Disabled);
}

// Disable voltage would cut a quick stop that is still braking: without standstill, disable
// fails and the drive keeps braking. Guards the wait for bit 10; the old code failed here too.
TEST_F(Motor402Drive, DisableDoesNotCutARunningQuickStop)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  EXPECT_FALSE(run([this] { return motor_->handleDisable(); }));
  EXPECT_EQ(state_, S::Quick_Stop_Active);
}

// With quick stop option codes 0..4 the drive goes on to Switch On Disabled on its own, and it
// need not report target reached on the way.
TEST_F(Motor402Drive, DisableSucceedsWhenTheDriveLeavesQuickStopOnItsOwn)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  auto result = std::async(std::launch::async, [this] { return motor_->handleDisable(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  set_state(S::Switch_On_Disabled);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_TRUE(result.get());
}

// A fault during the quick stop ends the wait: disable fails and leaves the fault alone,
// transition 15 (fault reset) is for ~/recover.
TEST_F(Motor402Drive, DisableDoesNotResetAFaultDuringQuickStop)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  auto result = std::async(std::launch::async, [this] { return motor_->handleDisable(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  set_state(S::Fault);
  while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) cycle();
  EXPECT_FALSE(result.get());
  cycle();
  cycle();
  EXPECT_EQ(state_, S::Fault);
}

// The controlword is a level. Enable left Switch On standing, then the drive fell back to Ready
// To Switch On (e.g. main power lost): after disable it must not switch on again (transition 3).
TEST_F(Motor402Drive, DisableDropsAStandingSwitchOn)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(run([this] { return motor_->handleDisable(); }));
  ASSERT_EQ(state_, S::Switched_On);
  set_state(S::Ready_To_Switch_On);
  EXPECT_TRUE(motor_->handleDisable());
  cycle();
  EXPECT_EQ(state_, S::Ready_To_Switch_On);
}

// Below Switched On the power stage is off already: disable must not energize the drive.
// From Ready To Switch On, walking up to Switched On (transition 3) would.
TEST_F(Motor402Drive, DisableLeavesAnAlreadyDisabledDriveAlone)
{
  for (S::InternalState state : {S::Switch_On_Disabled, S::Ready_To_Switch_On})
  {
    set_state(state);
    EXPECT_TRUE(motor_->handleDisable()) << state;
    cycle();
    EXPECT_NE(state_, S::Switched_On) << state;
  }
}

// A csv drive is held by 0x60FF := 0, an SDO download here. When the drive refuses it, enable
// must fail before transition 4, or the drive runs on its old velocity.
TEST_F(Motor402Drive, EnableFailsWhenTheHoldTargetCannotBeWritten)
{
  set_mode(MotorBase::Cyclic_Synchronous_Velocity);
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Switched_On);
  refuse_velocity_writes_ = true;
  cws_.clear();
  EXPECT_FALSE(run([this] { return motor_->handleEnable(); }));
  EXPECT_EQ(state_, S::Switched_On);
  expect_no_enable_operation();
}

// A csp drive is held by 0x607A := 0x6064. Without the position, enable must fail and leave
// 0x607A alone (0x6064's PDO copy is the EDS default 0, not the axis position).
TEST_F(Motor402Drive, EnableFailsWhenThePositionCannotBeRead)
{
  set_mode(MotorBase::Cyclic_Synchronous_Position);
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  bridge_->set_position_target(123);
  set_state(S::Switched_On);
  refuse_position_reads_ = true;
  cws_.clear();
  EXPECT_FALSE(run([this] { return motor_->handleEnable(); }));
  EXPECT_EQ(state_, S::Switched_On);
  expect_no_enable_operation();
  EXPECT_EQ(bridge_->position_target(), 123);
}

// The hold position comes from the drive, not from the PDO copy of 0x6064 (still 0 here).
TEST_F(Motor402Drive, EnableSeedsThePositionReadFromTheDrive)
{
  set_mode(MotorBase::Cyclic_Synchronous_Position);
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Switched_On);
  position_ = 1000;
  EXPECT_TRUE(run([this] { return motor_->handleEnable(); }));
  EXPECT_EQ(bridge_->position_target(), 1000);
}

// The drive enables in the mode it reports by SDO; the PDO copy of 0x6061 may still be stale.
TEST_F(Motor402Drive, EnableSeedsTheModeTheDriveReports)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Switched_On);
  mode_ = MotorBase::Cyclic_Synchronous_Velocity;  // the PDO copy still shows no mode
  velocity_ = 500;
  EXPECT_TRUE(run([this] { return motor_->handleEnable(); }));
  EXPECT_EQ(velocity_, 0);
}

// With switching_state Switched On, the drive waits disabled for 0x6061 and the axis can move.
// The final enable must hold it where it is then, not on the position read before the wait.
TEST_F(Motor402Drive, SwitchModeHoldsBeforeTheFinalEnable)
{
  motor_ = std::make_shared<ros2_canopen::Motor402>(bridge_, S::Switched_On, 0);
  motor_->set_diagnostic_status_msgs(nullptr, false);
  register_test_modes();
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(run([this] { return motor_->enterModeAndWait(9); }));
  position_ = 1000;
  sag_ = 200;
  targets_at_enable_.clear();
  ASSERT_TRUE(run([this] { return motor_->enterModeAndWait(8); }));
  ASSERT_FALSE(targets_at_enable_.empty());
  for (int32_t target : targets_at_enable_) EXPECT_EQ(target, 1200);
}

// A refused stop target for the old mode leaves the drive on its old target: the old mode
// must stay selected, so its controller can still steer the axis.
TEST_F(Motor402Drive, SwitchModeKeepsTheOldModeWhenTheSeedFails)
{
  register_test_modes();
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(run([this] { return motor_->enterModeAndWait(9); }));
  ASSERT_EQ(state_, S::Operation_Enable);
  refuse_velocity_writes_ = true;
  EXPECT_FALSE(run([this] { return motor_->enterModeAndWait(8); }));
  EXPECT_EQ(motor_->getMode(), 9);
}

// With method 35 a homed drive may never change its bits.
TEST_F(Motor402Drive, HomingFailsWithoutTheStartBit)
{
  ros2_canopen::DefaultHomingMode homing(bridge_, 1);
  homing.read(statusword(S::Operation_Enable) | HOMED);
  EXPECT_FALSE(homing.executeHoming());  // nobody calls write()
}

TEST_F(Motor402Drive, HomingConfirmedByTheDriveSucceeds)
{
  EXPECT_TRUE(home([](S::InternalState &) {}));
}

TEST_F(Motor402Drive, HomingNeedsTheConfirmationAfterAFault)
{
  // the statusword keeps the bits
  EXPECT_FALSE(home([](S::InternalState & next) { next = S::Fault; }));
}

TEST_F(Motor402Drive, HomingNeedsTheConfirmationAfterARestart)
{
  EXPECT_FALSE(home(
    [this](S::InternalState &)
    {
      gone_ = true;  // no PDO says so
      sdo_statusword_ = statusword(S::Switch_On_Disabled);
    }));
}

TEST_F(Motor402Drive, HomingNeedsTheConfirmationOfASilentDrive)
{
  EXPECT_FALSE(home(
    [this](S::InternalState &)
    {
      gone_ = true;
      on_loop([this] { master_->Command(lely::canopen::NmtCommand::STOP, 2); });
    }));
}

// The axis still brakes for 0.8 s when the drive is in homing mode; then the homing takes 0.5 s to
// show its start.
TEST_F(Motor402Drive, HomingHasOneSecondFromTheStartBit)
{
  using clock = std::chrono::steady_clock;
  using std::chrono::milliseconds;
  register_homing(17);
  clock::time_point mode_on{}, start{};
  on_cycle_ = [&](uint16_t cw, S::InternalState &)
  {
    const auto now = clock::now();
    if (mode_ != MotorBase::Homing) return;
    if (mode_on == clock::time_point{}) mode_on = now;
    if ((cw & START_BIT) && start == clock::time_point{}) start = now;
    sw_flags_ = HOMED;
    if (now - mode_on < milliseconds(800)) sw_flags_ &= ~(1U << S::SW_Target_reached);
    if (start == clock::time_point{}) return;
    if (now - start > milliseconds(500) && now - start < milliseconds(600)) sw_flags_ = 0;
  };
  EXPECT_TRUE(run([this] { return motor_->handleInit(); }));
}

TEST_F(Motor402Drive, RecoverAfterAFailedHomingSendsNoStartBit)
{
  register_homing(35);
  on_cycle_ = [](uint16_t cw, S::InternalState & next)
  {
    if (cw & START_BIT) next = S::Fault;
  };
  ASSERT_FALSE(run([this] { return motor_->handleInit(); }));
  on_cycle_ = nullptr;
  cws_.clear();
  EXPECT_TRUE(run([this] { return motor_->handleRecover(); }));
  EXPECT_EQ(state_, S::Operation_Enable);
  for (uint16_t cw : cws_) EXPECT_FALSE(cw & START_BIT) << std::hex << cw;
}

// The drive never shows a start: a start bit left up could begin the motion later.
TEST_F(Motor402Drive, HomingThatDoesNotStartDropsTheStartBit)
{
  register_homing(17);
  ASSERT_FALSE(run([this] { return motor_->handleInit(); }));
  bool sent = false;
  for (uint16_t cw : cws_) sent = sent || (cw & START_BIT);
  EXPECT_TRUE(sent);
  cycle();
  EXPECT_EQ(state_, S::Operation_Enable);
  EXPECT_FALSE(bridge_->controlword() & START_BIT);
}
