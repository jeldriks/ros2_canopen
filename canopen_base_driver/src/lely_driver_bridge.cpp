//   Copyright 2022 Christoph Hellmann Santos
//
//   Licensed under the Apache License, Version 2.0 (the "License");
//   you may not use this file except in compliance with the License.
//   You may obtain a copy of the License at
//
//   http://www.apache.org/licenses/LICENSE-2.0
//
//   Unless required by applicable law or agreed to in writing, software
//   distributed under the License is distributed on an "AS IS" BASIS,
//   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//   See the License for the specific language governing permissions and
//   limitations under the License.
//
#include "canopen_base_driver/lely_driver_bridge.hpp"
#include <bitset>
#include <memory>

const ros2_canopen::LelyBridgeErrCategory LelyBridgeErrCategoryInstance{};

std::error_code std::make_error_code(ros2_canopen::LelyBridgeErrc e)
{
  return {static_cast<int>(e), LelyBridgeErrCategoryInstance};
}

namespace ros2_canopen
{

const char * LelyBridgeErrCategory::name() const noexcept { return "LelyBridgeError"; }

std::string LelyBridgeErrCategory::message(int ev) const
{
  switch (static_cast<LelyBridgeErrc>(ev))
  {
    case LelyBridgeErrc::NotListedDevice:
      return "The CANopen device is not listed in object 1F81.";
    case LelyBridgeErrc::NoResponseOnDeviceType:
      return "No response received for upload request of object 1000.";
    case LelyBridgeErrc::DeviceTypeDifference:
      return "Value of object 1000 from CANopen device is different to value in object 1F84 "
             "(Device type).";
    case LelyBridgeErrc::VendorIdDifference:
      return "Value of object 1018:01 from CANopen device is different to value in object 1F85 "
             "(Vendor-ID).";
    case LelyBridgeErrc::HeartbeatIssue:
      return "Heartbeat event. No heartbeat message received from CANopen device.";
    case LelyBridgeErrc::NodeGuardingIssue:
      return "Node guarding event. No confirmation for guarding request received from CANopen "
             "device.";
    case LelyBridgeErrc::InconsistentProgramDownload:
      return "Objects for program download are not configured or inconsistent.";
    case LelyBridgeErrc::SoftwareUpdateRequired:
      return "Software update is required, but not allowed because of configuration or current "
             "status.";
    case LelyBridgeErrc::SoftwareDownloadFailed:
      return "Software update is required, but program download failed.";
    case LelyBridgeErrc::ConfigurationDownloadFailed:
      return "Configuration download failed.";
    case LelyBridgeErrc::StartErrorControlFailed:
      return "Heartbeat event during start error control service. No heartbeat message received "
             "from CANopen device during start error control service.";
    case LelyBridgeErrc::NmtSlaveInitiallyOperational:
      return "NMT slave was initially operational. (CANopen manager may resume operation with "
             "other CANopen devices)";
    case LelyBridgeErrc::ProductCodeDifference:
      return "Value of object 1018:02 from CANopen device is different to value in object 1F86 "
             "(Product code).";
    case LelyBridgeErrc::RevisionCodeDifference:
      return "Value of object 1018:03 from CANopen device is different to value in object 1F87 "
             "(Revision number).";
    case LelyBridgeErrc::SerialNumberDifference:
      return "Value of object 1018:04 from CANopen device is different to value in object 1F88 "
             "(Serial number).";
    case LelyBridgeErrc::TimeOut:
      return "The boot configure process timeout!";
    default:
      return "(unrecognized error)";
  }
}

void LelyDriverBridge::OnState(canopen::NmtState state) noexcept
{
  canopen::NmtState st = state;
  // We assume 1F80 bit 2 is false. All slaves are put into Operational after boot-up.
  // Lelycore does not track NMT states in this mode except BOOTUP.
  if (st == canopen::NmtState::BOOTUP)
  {
    st = canopen::NmtState::START;
    if (master_boots_) on_boot_up();
  }

  if (!nmt_state_is_set.load())
  {
    // We do not care so much about missing a message, rather push them through.
    std::unique_lock<std::mutex> lk(nmt_mtex, std::defer_lock);
    if (lk.try_lock())
    {
      nmt_state_is_set.store(true);
      nmt_state_promise.set_value(st);
    }
  }
}

void LelyDriverBridge::on_boot_up()
{
  std::scoped_lock<std::mutex> lck(boot_mtex);
  if (!booting_)
  {
    // The master boots the device now.
    booting_ = true;
    expected_boot_ups_ = resets_in_boot_;
    // Or does a boot from before this driver go on, which has lost what it wrote? Reset once more.
    restarted_in_boot_ = reset_pending_ && !boot_seen_;
    if (restarted_in_boot_) boot_discarded_ = true;
    if (boot_given_up_) boot_resets_ = 0;  // it was switched off meanwhile
  }
  else if (expected_boot_ups_-- <= 0)
  {
    restarted_in_boot_ = true;
  }
  boot_seen_ = true;
  reset_pending_ = false;
  heard_again_ = false;
  boot_done_ = false;
  if (booted.exchange(false))
  {
    boot_resets_ = 0;
    heartbeat_lost_.store(true);  // without its configuration it may never send one again
  }
  boot_problem_ = "It restarted.";
  boot_deadline_ = std::chrono::steady_clock::now() + boot_timeout_;
  boot_given_up_ = false;
}

void LelyDriverBridge::OnBoot(canopen::NmtState st, char es, const ::std::string & what) noexcept
{
  FiberDriver::OnBoot(st, es, what);
  std::unique_lock<std::mutex> lck(boot_mtex);
  booting_ = false;
  boot_seen_ = true;
  if (reset_pending_) return;  // the device is about to lose what this boot wrote
  this->boot_state = st;
  this->boot_status = es;
  this->boot_what = what;
  if ((es == 0 || es == 'L') && restarted_in_boot_)
  {
    this->boot_status = static_cast<char>(LelyBridgeErrc::ConfigurationDownloadFailed);
    this->boot_what = "It restarted after its configuration was written.";
  }
  restarted_in_boot_ = false;
  // Under boot_mtex, so wait_for_boot() sees booted and boot_done_ change together.
  // 'L' (slave was already operational) counts as booted, as in wait_for_boot().
  if (boot_status == 0 || boot_status == 'L')
  {
    booted.store(true);
    ++boots_;
    boot_resets_ = 0;
    // Lely restarts heartbeat consumption after a boot without a "resolved" event.
    heartbeat_timeout_.store(false);
  }
  else
  {
    booted.store(false);
    boot_problem_ = boot_what;
    boot_deadline_ = std::chrono::steady_clock::now();
    boot_given_up_ = false;
  }
  this->boot_done_ = true;
  boot_cond.notify_all();
}

void LelyDriverBridge::OnHeartbeat(bool occurred) noexcept
{
  FiberDriver::OnHeartbeat(occurred);
  heartbeat_timeout_.store(occurred);
  if (occurred)
  {
    {
      // The master resets the device now. It boots again, or supervise_boot() resets it once more.
      std::scoped_lock<std::mutex> lck(boot_mtex);
      boot_done_ = false;
      if (booted.exchange(false)) boot_resets_ = 0;
      heard_again_ = false;
      boot_problem_ = "Its heartbeat timed out.";
      boot_deadline_ = std::chrono::steady_clock::now() + boot_timeout_;
      boot_given_up_ = false;
    }
    heartbeat_lost_.store(true);
    RCLCPP_WARN(rclcpp::get_logger(name_), "Heartbeat timeout.");
  }
  else
  {
    {
      // It runs on, so the reset or its boot-up message is lost. Wait a second to be sure: the
      // reset may still be queued, and a device that restarts now misses its heartbeat before.
      std::scoped_lock<std::mutex> lck(boot_mtex);
      heard_again_ = !booted && !booting_;
      if (heard_again_) boot_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    }
    RCLCPP_INFO(rclcpp::get_logger(name_), "Heartbeat received again.");
  }
}

// void LelyDriverBridge::OnConfig(::std::function<void(::std::error_code ec)> res) noexcept
// {
//   std::cout << "OnConfig" << std::endl;
//   this->SubmitWait(
//     std::chrono::seconds(10),
//     [this, res](std::error_code ec)
//     {
//       std::cout << "OnConfig" << std::endl;
//       FiberDriver::OnConfig(res);
//     });
// }

std::string LelyDriverBridge::supervise_boot()
{
  constexpr int max_resets = 3;
  std::string message;
  {
    std::scoped_lock<std::mutex> lck(boot_mtex);
    if (
      booted.load() || (boot_given_up_ && !heard_again_) ||
      std::chrono::steady_clock::now() < boot_deadline_)
    {
      return "";
    }
    message = "The device is not configured: " + boot_problem_;
    if (booting_)
    {
      boot_given_up_ = true;  // until OnBoot()
      return message + " Its boot still runs after the boot timeout.";
    }
    if (heard_again_)
    {
      // It was cut off and has not received the resets so far.
      heard_again_ = false;
      boot_given_up_ = false;
      boot_resets_ = 0;
    }
    if (boot_resets_ == max_resets)
    {
      boot_given_up_ = true;
      return message + " Giving up after " + std::to_string(max_resets) + " resets.";
    }
    ++boot_resets_;
    boot_deadline_ = std::chrono::steady_clock::now() + boot_timeout_;
  }
  try
  {
    // The boot-up message that follows starts the boot. Starting it here could write parameters
    // to a drive that missed the reset and is still enabled.
    nmt_command(canopen::NmtCommand::RESET_NODE);
  }
  catch (const std::exception & e)
  {
    return message + " Could not reset it: " + e.what();
  }
  return message + " Resetting it.";
}

void LelyDriverBridge::OnRpdoWrite(uint16_t idx, uint8_t subidx) noexcept
{
  lely::COSub * sub = this->dictionary_->find(idx, subidx);
  if (sub == nullptr)
  {
    std::cout << "OnRpdoWrite: id=" << (unsigned int)this->get_id() << " index=0x" << std::hex
              << (unsigned int)idx << " subindex=" << (unsigned int)subidx
              << " object does not exist" << std::endl;
    return;
  }
  uint8_t co_def = (uint8_t)sub->getType();
  uint32_t data = 0;
  switch (co_def)
  {
    case CO_DEFTYPE_BOOLEAN:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_BOOLEAN>((bool)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_BOOLEAN>(), 1);
      break;
    }
    case CO_DEFTYPE_UNSIGNED8:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_UNSIGNED8>((uint8_t)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_UNSIGNED8>(), 1);
      break;
    }
    case CO_DEFTYPE_INTEGER8:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_INTEGER8>((int8_t)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_INTEGER8>(), 1);
      break;
    }
    case CO_DEFTYPE_UNSIGNED16:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_UNSIGNED16>((uint16_t)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_UNSIGNED16>(), 2);
      break;
    }
    case CO_DEFTYPE_INTEGER16:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_INTEGER16>((int16_t)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_INTEGER16>(), 2);
      break;
    }
    case CO_DEFTYPE_UNSIGNED32:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_UNSIGNED32>((uint32_t)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_UNSIGNED32>(), 4);
      break;
    }
    case CO_DEFTYPE_INTEGER32:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_INTEGER32>((int32_t)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_INTEGER32>(), 4);
      break;
    }
    case CO_DEFTYPE_REAL32:
    {
      std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
      sub->setVal<CO_DEFTYPE_REAL32>((float)rpdo_mapped[idx][subidx]);
      std::memcpy(&data, &sub->getVal<CO_DEFTYPE_REAL32>(), 4);
      break;
    }
    default:
      std::cerr << "Unsupported CO_DEFTYPE: " << std::hex << (unsigned int)co_def << std::endl;
      return;
  }
  COData codata = {idx, subidx, data};

  //  We do not care so much about missing a message, rather push them through.
  rpdo_queue->push(codata);
}

void LelyDriverBridge::OnEmcy(uint16_t eec, uint8_t er, uint8_t msef[5]) noexcept
{
  FiberDriver::OnEmcy(eec, er, msef);

  COEmcy emcy;
  emcy.eec = eec;
  emcy.er = er;
  for (int i = 0; i < 5; i++) emcy.msef[i] = msef[i];

  emcy_queue->push(emcy);
}

std::future<bool> LelyDriverBridge::async_sdo_write(COData data)
{
  std::unique_lock<std::mutex> lck(sdo_mutex);
  sdo_cond.wait(lck, [this] { return !running; });
  running = true;

  sdo_write_data_promise = std::make_shared<std::promise<bool>>();
  lely::COSub * sub = this->dictionary_->find(data.index_, data.subindex_);
  if (sub == nullptr)
  {
    std::cout << "async_sdo_write: id=" << (unsigned int)this->get_id() << " index=0x" << std::hex
              << (unsigned int)data.index_ << " subindex=" << (unsigned int)data.subindex_
              << " object does not exist" << std::endl;
    this->sdo_write_data_promise->set_value(false);
    this->running = false;
    this->sdo_cond.notify_one();
    return sdo_write_data_promise->get_future();
  }
  uint8_t co_def = (uint8_t)sub->getType();
  try
  {
    switch (co_def)
    {
      case CO_DEFTYPE_BOOLEAN:
        this->submit_write<bool>(data);
        break;
      case CO_DEFTYPE_UNSIGNED8:
        this->submit_write<uint8_t>(data);
        break;
      case CO_DEFTYPE_INTEGER8:
        this->submit_write<int8_t>(data);
        break;
      case CO_DEFTYPE_UNSIGNED16:
        this->submit_write<uint16_t>(data);
        break;
      case CO_DEFTYPE_INTEGER16:
        this->submit_write<int16_t>(data);
        break;
      case CO_DEFTYPE_UNSIGNED32:
        this->submit_write<uint32_t>(data);
        break;
      case CO_DEFTYPE_INTEGER32:
        this->submit_write<int32_t>(data);
        break;
      case CO_DEFTYPE_REAL32:
        this->submit_write<float>(data);
        break;
      default:
        throw lely::canopen::SdoError(
          this->get_id(), data.index_, data.subindex_, lely::canopen::SdoErrc::TYPE_LEN,
          "unsupported data type");
    }
  }
  catch (const std::exception &)
  {
    this->sdo_write_data_promise->set_exception(std::current_exception());
    this->running = false;
    this->sdo_cond.notify_one();
  }

  return sdo_write_data_promise->get_future();
}

std::future<COData> LelyDriverBridge::async_sdo_read(COData data)
{
  std::unique_lock<std::mutex> lck(sdo_mutex);
  sdo_cond.wait(lck, [this] { return !running; });
  running = true;

  sdo_read_data_promise = std::make_shared<std::promise<COData>>();
  lely::COSub * sub = this->dictionary_->find(data.index_, data.subindex_);
  if (sub == nullptr)
  {
    std::cout << "async_sdo_read: id=" << (unsigned int)this->get_id() << " index=0x" << std::hex
              << (unsigned int)data.index_ << " subindex=" << (unsigned int)data.subindex_
              << " object does not exist" << std::endl;
    try
    {
      throw lely::canopen::SdoError(
        this->get_id(), data.index_, data.subindex_, lely::canopen::SdoErrc::NO_OBJ);
    }
    catch (...)
    {
      this->sdo_read_data_promise->set_exception(std::current_exception());
    }
    this->running = false;
    this->sdo_cond.notify_one();
    return sdo_read_data_promise->get_future();
  }
  uint8_t co_def = (uint8_t)sub->getType();
  try
  {
    switch (co_def)
    {
      case CO_DEFTYPE_BOOLEAN:
        this->submit_read<bool>(data);
        break;
      case CO_DEFTYPE_UNSIGNED8:
        this->submit_read<uint8_t>(data);
        break;
      case CO_DEFTYPE_INTEGER8:
        this->submit_read<int8_t>(data);
        break;
      case CO_DEFTYPE_UNSIGNED16:
        this->submit_read<uint16_t>(data);
        break;
      case CO_DEFTYPE_INTEGER16:
        this->submit_read<int16_t>(data);
        break;
      case CO_DEFTYPE_UNSIGNED32:
        this->submit_read<uint32_t>(data);
        break;
      case CO_DEFTYPE_INTEGER32:
        this->submit_read<int32_t>(data);
        break;
      case CO_DEFTYPE_REAL32:
        this->submit_read<float>(data);
        break;
      default:
        throw lely::canopen::SdoError(
          this->get_id(), data.index_, data.subindex_, lely::canopen::SdoErrc::TYPE_LEN,
          "unsupported data type");
    }
  }
  catch (const std::exception &)
  {
    this->sdo_read_data_promise->set_exception(std::current_exception());
    this->running = false;
    this->sdo_cond.notify_one();
  }
  return sdo_read_data_promise->get_future();
}

std::future<canopen::NmtState> LelyDriverBridge::async_request_nmt()
{
  std::scoped_lock<std::mutex> lk(nmt_mtex);
  nmt_state_is_set.store(false);
  nmt_state_promise = std::promise<canopen::NmtState>();
  return nmt_state_promise.get_future();
}

std::shared_ptr<SafeQueue<COData>> LelyDriverBridge::get_rpdo_queue() { return rpdo_queue; }

std::shared_ptr<SafeQueue<COEmcy>> LelyDriverBridge::get_emcy_queue() { return emcy_queue; }

void LelyDriverBridge::tpdo_transmit(COData data)
{
  lely::COSub * sub = this->dictionary_->find(data.index_, data.subindex_);
  if (sub == nullptr)
  {
    std::cout << "async_pdo_write: id=" << (unsigned int)get_id() << " index=0x" << std::hex
              << (unsigned int)data.index_ << " subindex=" << (unsigned int)data.subindex_
              << " object does not exist" << std::endl;
    return;
  }
  uint8_t co_def = (uint8_t)sub->getType();
  try
  {
    switch (co_def)
    {
      case CO_DEFTYPE_BOOLEAN:
      {
        bool val;
        std::memcpy(&val, &data.data_, sizeof(bool));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_BOOLEAN>(val);
        break;
      }
      case CO_DEFTYPE_UNSIGNED8:
      {
        uint8_t val;
        std::memcpy(&val, &data.data_, sizeof(uint8_t));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_UNSIGNED8>(val);
        break;
      }
      case CO_DEFTYPE_INTEGER8:
      {
        int8_t val;
        std::memcpy(&val, &data.data_, sizeof(int8_t));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_INTEGER8>(val);
        break;
      }
      case CO_DEFTYPE_UNSIGNED16:
      {
        uint16_t val;
        std::memcpy(&val, &data.data_, sizeof(uint16_t));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_UNSIGNED16>(val);
        break;
      }
      case CO_DEFTYPE_INTEGER16:
      {
        int16_t val;
        std::memcpy(&val, &data.data_, sizeof(int16_t));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_INTEGER16>(val);
        break;
      }
      case CO_DEFTYPE_UNSIGNED32:
      {
        uint32_t val;
        std::memcpy(&val, &data.data_, sizeof(uint32_t));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_UNSIGNED32>(val);
        break;
      }
      case CO_DEFTYPE_INTEGER32:
      {
        int32_t val;
        std::memcpy(&val, &data.data_, sizeof(int32_t));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_INTEGER32>(val);
        break;
      }
      case CO_DEFTYPE_REAL32:
      {
        float val;
        std::memcpy(&val, &data.data_, sizeof(float));
        tpdo_mapped[data.index_][data.subindex_] = val;
        std::scoped_lock<std::mutex> lck(this->dictionary_mutex_);
        sub->setVal<CO_DEFTYPE_REAL32>(val);
        break;
      }
      default:
        std::cout << "async_pdo_write: id=" << (unsigned int)get_id() << " index=0x" << std::hex
                  << (unsigned int)data.index_ << " subindex=" << (unsigned int)data.subindex_
                  << " type=" << std::hex << (unsigned int)co_def
                  << " data:" << (uint32_t)data.data_
                  << "TYPE NOT IMPLEMENTED - DATA WILL NOT BE WRTITTEN!!" << std::endl;
        return;
    }
    tpdo_mapped[data.index_][data.subindex_].WriteEvent();
    // Reduce the amount of output - this is not needed as it is on every write
    // std::cout << "async_pdo_write: id=" << (unsigned int)get_id() << " index=0x" << std::hex
    //           << (unsigned int)data.index_ << " subindex=" << (unsigned int)data.subindex_
    //           << " type=" << std::hex << (unsigned int)co_def << " data:" << (uint32_t)data.data_
    //           << std::endl;
  }
  catch (lely::canopen::SdoError & e)
  {
    std::cout << "async_pdo_write: id=" << (unsigned int)get_id() << " index=0x" << std::hex
              << (unsigned int)data.index_ << " subindex=" << (unsigned int)data.subindex_
              << " type=" << std::hex << (unsigned int)co_def << e.what() << std::endl;
    return;
  }
}

void LelyDriverBridge::nmt_command(canopen::NmtCommand command)
{
  this->master.Command(command, nodeid);
}

uint8_t LelyDriverBridge::get_id() { return nodeid; }
}  // namespace ros2_canopen
