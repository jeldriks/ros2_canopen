//    Copyright 2023 Christoph Hellmann Santos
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
#include "canopen_402_driver/default_homing_mode.hpp"
using namespace ros2_canopen;

template <uint16_t mask, uint16_t not_equal>
struct masked_status_not_equal
{
  uint16_t & status_;
  masked_status_not_equal(uint16_t & status) : status_(status) {}
  bool operator()() const { return (status_ & mask) != not_equal; }
};
bool DefaultHomingMode::start()
{
  execute_ = false;
  return read(0);
}
bool DefaultHomingMode::read(const uint16_t & sw)
{
  std::scoped_lock lock(mutex_);
  uint16_t old = status_;
  status_ = sw & (MASK_Reached | MASK_Attained | MASK_Error);
  if (old != status_)
  {
    cond_.notify_all();
  }
  return true;
}
bool DefaultHomingMode::write(Mode::OpModeAccesser & cw)
{
  cw = 0;
  if (execute_)
  {
    cw.set(CW_StartHoming);
    std::scoped_lock lock(mutex_);
    if (!start_sent_)
    {
      start_sent_ = true;
      cond_.notify_all();
    }
    return true;
  }
  return false;
}

bool DefaultHomingMode::executeHoming()
{
  // Apply channel offset to object dictionary index
  int hmode = driver->universal_get_value<int8_t>(base_index + channel_offset_, 0x0);
  if (hmode == 0)
  {
    return true;
  }
  /// @ get abs time from canopen_master
  std::chrono::steady_clock::time_point prepare_time =
    std::chrono::steady_clock::now() + std::chrono::seconds(1);
  // ensure homing is not running
  std::unique_lock lock(mutex_);
  if (!cond_.wait_until(
        lock, prepare_time, masked_status_not_equal<MASK_Error | MASK_Reached, 0>(status_)))
  {
    return error("could not prepare homing");
  }
  if (status_ & MASK_Error)
  {
    return error("homing error before start");
  }

  const bool was_attained = status_ & MASK_Attained;
  start_sent_ = false;
  execute_ = true;

  // Motor402 calls write() only while the drive is in Operation Enabled
  if (!cond_.wait_until(lock, prepare_time, [this] { return start_sent_; }))
  {
    return error("homing start bit not sent");
  }
  prepare_time = std::chrono::steady_clock::now() + std::chrono::seconds(1);

  // ensure start
  if (was_attained)
  {
    // The bit is from the homing before; it proves nothing until the drive has seen the start bit.
    // Methods 35 and 37 take the position at once, so the drive may never clear it. Any other
    // method moves: going on would drop the start bit and end the motion without a reference.
    const bool moves = hmode != 35 && hmode != 37;
    const bool cleared = cond_.wait_until(
      lock, moves ? prepare_time : std::chrono::steady_clock::now() + start_time_,
      masked_status_not_equal<
        MASK_Error | MASK_Attained | MASK_Reached, MASK_Attained | MASK_Reached>(status_));
    if (!cleared && moves)
    {
      return error("homing did not start");
    }
  }
  else if (!cond_.wait_until(
             lock, prepare_time,
             masked_status_not_equal<MASK_Error | MASK_Attained | MASK_Reached, MASK_Reached>(
               status_)))
  {
    return error("homing did not start");
  }
  if (status_ & MASK_Error)
  {
    return error("homing error at start");
  }

  //  std::chrono::steady_clock::time_point finish_time =
  //    std::chrono::steady_clock::now() + std::chrono::seconds(10);  //
  //
  std::chrono::steady_clock::time_point finish_time =
    std::chrono::steady_clock::now() + std::chrono::seconds(homing_timeout_seconds_);  //

  // wait for attained
  if (!cond_.wait_until(
        lock, finish_time, masked_status_not_equal<MASK_Error | MASK_Attained, 0>(status_)))
  {
    return error("homing not attained");
  }
  if (status_ & MASK_Error)
  {
    return error("homing error during process");
  }

  // wait for motion stop
  if (!cond_.wait_until(
        lock, finish_time, masked_status_not_equal<MASK_Error | MASK_Reached, 0>(status_)))
  {
    return error("homing did not stop");
  }
  if (status_ & MASK_Error)
  {
    return error("homing error during stop");
  }

  lock.unlock();  // read() needs it, and an SDO request can take a while

  // The bits can still be those of the homing before: the drive has faulted, was disabled, or is
  // gone or restarted, and then the copy of its last PDO stays as it was. Ask the drive itself.
  uint16_t sw = 0;
  bool answered = false;
  try
  {
    answered = driver->sync_sdo_read_typed<uint16_t>(
      status_index + channel_offset_, 0x0, sw, std::chrono::seconds(homing_timeout_seconds_));
  }
  catch (const std::exception & e)
  {
    std::cout << e.what() << std::endl;
  }
  if (
    !answered ||
    (sw & (MASK_State | MASK_Attained | MASK_Error)) != (STATE_Enabled | MASK_Attained))
  {
    return error("drive does not confirm the homing");
  }

  execute_ = false;
  return true;
}
