//    Copyright 2026 ros2_canopen contributors
//
//    Licensed under the Apache License, Version 2.0 (the "License");
//    you may not use this file except in compliance with the License.
//    You may obtain a copy of the License at
//
//        http://www.apache.org/licenses/LICENSE-2.0
//
//    Unless required by applicable law or agreed to in writing, software
//    distributed under the License is distributed on an "AS IS" BASIS,
//    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//    See the License for the specific language governing permissions and
//    limitations under the License.

// A device that restarts, during its boot or later, must get its whole configuration again before
// the driver calls it booted. Master and device run on two threads on a virtual CAN bus.

#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <iterator>
#include <lely/coapp/slave.hpp>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include "canopen_base_driver/node_interfaces/node_canopen_base_driver.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace
{
// An event loop with its thread. run() returns when the task has run there.
struct Loop
{
  lely::io::Context ctx;
  lely::io::Poll poll{ctx};
  lely::ev::Loop loop{poll.get_poll()};
  lely::ev::Executor exec{loop.get_executor()};
  lely::io::Timer timer{poll, exec, CLOCK_MONOTONIC};
  std::thread thread;

  void start()
  {
    thread = std::thread(
      [this]
      {
        lely::ev::FiberThread fibers;
        std::error_code ec;
        loop.run(ec);
      });
  }

  void run(const std::function<void()> & f)
  {
    std::promise<void> done;
    exec.post(
      [&]
      {
        f();
        done.set_value();
      });
    done.get_future().wait();
  }

  void stop()
  {
    loop.stop();
    thread.join();
  }
};

struct Device : lely::canopen::BasicSlave
{
  using lely::canopen::BasicSlave::BasicSlave;
  using lely::canopen::BasicSlave::OnRead;
  using lely::canopen::BasicSlave::OnWrite;
  using lely::canopen::BasicSlave::operator[];
};

class DeviceBoot : public ::testing::Test
{
protected:
  lely::io::IoGuard io_guard_;
  Loop master_loop_;
  Loop device_loop_;
  lely::io::VirtualCanController ctrl_{master_loop_.timer.get_clock()};
  lely::io::VirtualCanChannel master_chan_{master_loop_.ctx, master_loop_.exec};
  lely::io::VirtualCanChannel device_chan_{device_loop_.ctx, device_loop_.exec};
  std::shared_ptr<lely::canopen::AsyncMaster> master_;
  std::unique_ptr<Device> device_;
  std::string bus_{"plain"};
  std::chrono::milliseconds boot_timeout_{1500};
  std::string device_eds_{BOOT_TEST_DIR "/drive.eds"};
  std::shared_ptr<ros2_canopen::LelyDriverBridge> bridge_;
  std::atomic<std::chrono::milliseconds> restart_time_{0ms};  // off the bus after a reset
  std::atomic<bool> restarting_{false};
  std::future<void> restart_;
  std::function<void()> on_write_;      // called once when 0x2001 is written, before 0x2002
  std::atomic<int> refused_writes_{0};  // the next writes to 0x2001 fail
  std::atomic<int> refused_reads_{0};   // the next reads of the vendor-ID fail
  std::atomic<bool> cut_at_first_request_{false};  // the bus is cut before that answer
  std::atomic<int> resets_{0};                     // reset node commands the device received
  std::atomic<int> resets_before_write_{0};        // the same when 0x2001 was last written
  std::atomic<int> configurations_{0};             // writes to 0x2002
  std::atomic<int> booted_too_early_{0};  // the driver called the device booted during a write

  void SetUp() override
  {
    master_chan_.open(ctrl_);
    master_ = std::make_shared<lely::canopen::AsyncMaster>(
      master_loop_.timer, master_chan_, bus_ + "/master.dcf", "", 1);
    // Long enough for a busy host: a thread that waits for the CPU must not look like a loss.
    master_->SetTimeout(500ms);
    device_ = std::make_unique<Device>(device_loop_.timer, device_chan_, device_eds_, "", 2);
    device_->OnCommand(
      [this](lely::canopen::NmtCommand cs)
      {
        if (cs != lely::canopen::NmtCommand::RESET_NODE) return;
        ++resets_;
        if (restart_time_.load() == 0ms || restarting_.exchange(true)) return;
        device_chan_.close();
        restart_ = std::async(
          std::launch::async,
          [this]
          {
            std::this_thread::sleep_for(restart_time_.load());
            start_device();
            restarting_ = false;
          });
      });
    device_->OnRead<uint32_t>(
      0x1000, 0,
      [this](uint16_t, uint8_t, uint32_t &) -> std::error_code
      {
        if (cut_at_first_request_.exchange(false)) device_chan_.close();
        return {};
      });
    device_->OnRead<uint32_t>(
      0x1018, 1,
      [this](uint16_t, uint8_t, uint32_t &) -> std::error_code
      {
        if (refused_reads_ <= 0) return {};
        --refused_reads_;
        return lely::canopen::SdoErrc::DATA_DEV;
      });
    device_->OnWrite<uint32_t>(
      0x2001, 0,
      [this](uint16_t, uint8_t, uint32_t &, uint32_t) -> std::error_code
      {
        auto bridge = std::atomic_load(&bridge_);
        if (bridge && bridge->is_booted()) ++booted_too_early_;
        resets_before_write_ = resets_.load();
        if (auto on_write = std::exchange(on_write_, nullptr)) on_write();
        if (refused_writes_ <= 0) return {};
        --refused_writes_;
        return lely::canopen::SdoErrc::DATA_DEV;
      });
    device_->OnWrite<uint32_t>(
      0x2002, 0,
      [this](uint16_t, uint8_t, uint32_t &, uint32_t) -> std::error_code
      {
        ++configurations_;
        return {};
      });
    device_loop_.start();
    master_loop_.start();
  }

  void create_bridge()
  {
    std::shared_ptr<ros2_canopen::LelyDriverBridge> bridge;
    master_loop_.run(
      [&]
      {
        bridge = std::make_shared<ros2_canopen::LelyDriverBridge>(
          master_loop_.exec, *master_, 2, "device", BOOT_TEST_DIR "/drive.eds", bus_ + "/drive.bin",
          100ms, boot_timeout_);
      });
    std::atomic_store(&bridge_, bridge);
  }

  // The device starts after the master has sent its reset to all, so it boots only once.
  void start()
  {
    master_loop_.run([&] { master_->Reset(); });
    std::this_thread::sleep_for(200ms);
    start_device();
  }

  void start_device()
  {
    device_loop_.run(
      [&]
      {
        device_chan_.open(ctrl_);
        device_->Reset();
      });
  }

  void boot()
  {
    create_bridge();
    start();
  }

  void TearDown() override
  {
    if (restart_.valid()) restart_.wait();
    auto bridge = std::atomic_exchange(&bridge_, {});
    master_loop_.run([&] { bridge.reset(); });
    // Before the loops stop: their destructors wait for tasks that run there.
    master_.reset();
    device_.reset();
    master_loop_.stop();
    device_loop_.stop();
  }

  bool configured()
  {
    bool ok = false;
    device_loop_.run(
      [&]
      {
        ok = (*device_)[0x2000][0].Get<uint32_t>() == 11u &&
             (*device_)[0x2001][0].Get<uint32_t>() == 22u &&
             (*device_)[0x2002][0].Get<uint32_t>() == 33u;
      });
    return ok;
  }

  // As the driver's thread does, until the device is booted. Collects what would be logged.
  bool supervise_until_booted(std::chrono::milliseconds limit = 15s)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!bridge_->is_booted())
    {
      const std::string message = bridge_->supervise_boot();
      if (!message.empty()) messages_.push_back(message);
      if (std::chrono::steady_clock::now() > end) return false;
      std::this_thread::sleep_for(5ms);
    }
    return true;
  }

  // On a busy host the first boot may fail and is repeated.
  bool boot_until_ready()
  {
    boot();
    const bool ready = supervise_until_booted();
    messages_.clear();
    return ready;
  }

  bool wait_until(const std::function<bool()> & condition)
  {
    const auto end = std::chrono::steady_clock::now() + 15s;
    while (!condition())
    {
      if (std::chrono::steady_clock::now() > end) return false;
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  std::vector<std::string> messages_;
};

// A device that keeps its heartbeat time. The others send none until they are configured, so a
// boot that lost the configuration fails for the missing heartbeat, too.
class DeviceBootWithHeartbeat : public DeviceBoot
{
protected:
  DeviceBootWithHeartbeat()
  {
    std::ifstream in(device_eds_);
    std::string eds{std::istreambuf_iterator<char>(in), {}};
    const std::string off = "DefaultValue=0";
    eds.replace(eds.find(off, eds.find("[1017]")), off.size(), "DefaultValue=50");
    device_eds_ = "plain/drive_with_heartbeat.eds";
    std::ofstream(device_eds_) << eds;
  }
};
}  // namespace

TEST_F(DeviceBoot, RestartAfterTheBootIsConfiguredBeforeItCounts)
{
  ASSERT_TRUE(boot_until_ready());
  EXPECT_TRUE(configured());
  const int before = configurations_;

  booted_too_early_ = 0;
  device_loop_.run([&] { device_->Reset(); });
  ASSERT_TRUE(wait_until([&] { return configurations_ > before; }));
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_EQ(booted_too_early_, 0);
  EXPECT_TRUE(messages_.empty()) << messages_[0];  // the master did it on the boot-up message
  EXPECT_TRUE(bridge_->heartbeat_lost());
  EXPECT_TRUE(bridge_->reset_heartbeat_lost());
}

// The parameters written before the restart are gone, those written after it are not.
TEST_F(DeviceBootWithHeartbeat, RestartDuringTheBootDoesNotLeaveHalfAConfiguration)
{
  on_write_ = [this] { device_loop_.exec.post([this] { device_->Reset(); }); };
  boot();
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
}

// The driver is loaded while the master already boots the device, and resets it after a timeout.
TEST_F(DeviceBootWithHeartbeat, ResetDuringTheBootDoesNotLeaveHalfAConfiguration)
{
  std::promise<void> writing, go_on;
  on_write_ = [&]
  {
    writing.set_value();
    go_on.get_future().wait();
  };
  start();
  writing.get_future().wait();
  create_bridge();
  bridge_->reset_to_boot();
  go_on.set_value();
  EXPECT_THROW(bridge_->wait_for_boot(), std::system_error);
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
}

TEST_F(DeviceBoot, ResetBeforeTheBootDoesNotCountAsRestart)
{
  ASSERT_TRUE(boot_until_ready());
  const int resets = resets_;
  bridge_->reset_to_boot();
  EXPECT_NO_THROW(bridge_->wait_for_boot());
  EXPECT_GT(resets_, resets);
  EXPECT_TRUE(configured());
}

// Neither the reset the master sends on the timeout nor the boot-up message of the device arrive,
// and without its configuration the device sends no heartbeat.
TEST_F(DeviceBoot, LostBootUpMessageIsNoticed)
{
  ASSERT_TRUE(boot_until_ready());
  device_loop_.run([&] { device_chan_.close(); });
  ASSERT_TRUE(wait_until([&] { return bridge_->heartbeat_lost(); }));
  EXPECT_FALSE(bridge_->is_booted());
  EXPECT_NE(bridge_->boot_problem().find("heartbeat"), std::string::npos);
  std::this_thread::sleep_for(200ms);
  device_loop_.run([&] { device_->Reset(); });
  std::this_thread::sleep_for(200ms);
  device_loop_.run([&] { device_chan_.open(ctrl_); });
  EXPECT_FALSE(bridge_->reset_heartbeat_lost());
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_TRUE(bridge_->reset_heartbeat_lost());
  EXPECT_FALSE(messages_.empty());
}

// The drive missed the reset and still runs, perhaps enabled, with its old configuration.
TEST_F(DeviceBoot, DeviceThatMissedTheResetIsResetBeforeItIsConfigured)
{
  ASSERT_TRUE(boot_until_ready());
  device_loop_.run([&] { device_chan_.close(); });
  ASSERT_TRUE(wait_until([&] { return bridge_->heartbeat_lost(); }));
  std::this_thread::sleep_for(200ms);
  const int resets = resets_;
  device_loop_.run([&] { device_chan_.open(ctrl_); });
  std::this_thread::sleep_for(300ms);  // its heartbeat is back
  EXPECT_FALSE(bridge_->is_booted());
  EXPECT_FALSE(bridge_->reset_heartbeat_lost());
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_GT(resets_before_write_, resets);
}

// The same is not worth waiting for the whole boot timeout: the drive is heard all the time.
TEST_F(DeviceBoot, DeviceThatIsHeardAgainIsResetSoon)
{
  boot_timeout_ = 20s;
  ASSERT_TRUE(boot_until_ready());
  device_loop_.run([&] { device_chan_.close(); });
  ASSERT_TRUE(wait_until([&] { return bridge_->heartbeat_lost(); }));
  std::this_thread::sleep_for(200ms);
  device_loop_.run([&] { device_chan_.open(ctrl_); });
  EXPECT_TRUE(supervise_until_booted(10s));
  EXPECT_TRUE(configured());
}

// Unplugged for longer than all the resets, but it never restarted.
TEST_F(DeviceBoot, DeviceThatIsHeardAfterGivingUpIsReset)
{
  ASSERT_TRUE(boot_until_ready());
  device_loop_.run([&] { device_chan_.close(); });
  ASSERT_TRUE(wait_until([&] { return bridge_->heartbeat_lost(); }));
  EXPECT_FALSE(supervise_until_booted(9s));
  ASSERT_EQ(messages_.size(), 4u);  // three resets, and nothing more after this one
  EXPECT_NE(messages_[3].find("Giving up"), std::string::npos) << messages_[3];
  const int resets = resets_;
  device_loop_.run([&] { device_chan_.open(ctrl_); });
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_EQ(resets_, resets + 1);
}

// The same, but it is back just before the driver gives up.
TEST_F(DeviceBoot, DeviceThatIsHeardAfterTheLastResetIsReset)
{
  ASSERT_TRUE(boot_until_ready());
  device_loop_.run([&] { device_chan_.close(); });
  ASSERT_TRUE(wait_until([&] { return bridge_->heartbeat_lost(); }));
  int sent = 0;
  ASSERT_TRUE(wait_until([&] { return !bridge_->supervise_boot().empty() && ++sent == 3; }));
  std::this_thread::sleep_for(200ms);  // or it still receives this reset
  const int resets = resets_;
  device_loop_.run([&] { device_chan_.open(ctrl_); });
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_EQ(resets_, resets + 1);
}

// The master hears the heartbeats that waited during its stall, and only then its reset arrives.
TEST_F(DeviceBoot, DeviceThatRestartsSlowlyIsNotResetAgain)
{
  boot_timeout_ = 20s;
  ASSERT_TRUE(boot_until_ready());
  restart_time_ = 1500ms;
  master_loop_.run([] { std::this_thread::sleep_for(800ms); });
  ASSERT_TRUE(wait_until([&] { return !bridge_->is_booted(); }));
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_TRUE(messages_.empty()) << messages_[0];
}

// An unanswered SDO request ends the boot, here the check of the vendor-ID.
TEST_F(DeviceBoot, BootThatEndsInACheckIsRepeated)
{
  ASSERT_TRUE(boot_until_ready());
  refused_reads_ = 1;
  device_loop_.run([&] { device_->Reset(); });
  ASSERT_TRUE(wait_until([&] { return refused_reads_ == 0; }));
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  ASSERT_FALSE(messages_.empty());
  EXPECT_NE(messages_[0].find("Vendor-ID"), std::string::npos) << messages_[0];
}

TEST_F(DeviceBoot, FailedConfigurationIsRepeated)
{
  ASSERT_TRUE(boot_until_ready());
  refused_writes_ = 1;
  device_loop_.run([&] { device_->Reset(); });
  ASSERT_TRUE(wait_until([&] { return refused_writes_ == 0; }));
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  ASSERT_FALSE(messages_.empty());
  EXPECT_NE(messages_[0].find("Configuration download failed"), std::string::npos) << messages_[0];
}

TEST_F(DeviceBoot, DeviceThatCannotBeConfiguredIsReportedOnceAndStaysUnusable)
{
  ASSERT_TRUE(boot_until_ready());
  refused_writes_ = 1000;
  device_loop_.run([&] { device_->Reset(); });
  ASSERT_TRUE(wait_until([&] { return refused_writes_ < 1000; }));
  EXPECT_FALSE(supervise_until_booted(5s));
  const auto count = [this](const char * text)
  {
    return std::count_if(
      messages_.begin(), messages_.end(),
      [text](const std::string & message) { return message.find(text) != std::string::npos; });
  };
  EXPECT_EQ(count("Resetting it"), 3);
  EXPECT_EQ(count("Giving up"), 1);
  EXPECT_FALSE(bridge_->boot_problem().empty());
  EXPECT_TRUE(bridge_->heartbeat_lost());
  EXPECT_FALSE(bridge_->reset_heartbeat_lost());

  // Repaired and switched on again.
  refused_writes_ = 0;
  device_loop_.run([&] { device_->Reset(); });
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
}

// The master hears no heartbeat for longer than the timeout and resets a device that is fine.
TEST_F(DeviceBoot, StalledMasterConfiguresTheDevicesItResets)
{
  ASSERT_TRUE(boot_until_ready());
  const int before = configurations_;
  booted_too_early_ = 0;
  master_loop_.run([] { std::this_thread::sleep_for(800ms); });
  ASSERT_TRUE(wait_until([&] { return configurations_ > before; }));
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_EQ(booted_too_early_, 0);
}

// A boot that takes longer than the boot timeout. Lely starts no other one before it ends.
TEST_F(DeviceBoot, SlowBootIsReportedButNotReset)
{
  ASSERT_TRUE(boot_until_ready());
  master_loop_.run([&] { master_->SetTimeout(10s); });
  on_write_ = [] { std::this_thread::sleep_for(2500ms); };
  device_loop_.run([&] { device_->Reset(); });
  const int resets = resets_;
  ASSERT_TRUE(wait_until([&] { return !bridge_->is_booted(); }));
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
  EXPECT_EQ(resets_, resets);
  ASSERT_EQ(messages_.size(), 1u);
  EXPECT_NE(messages_[0].find("still runs"), std::string::npos) << messages_[0];
}

// Lely asks such a device again and again; the boot goes on when it answers.
TEST_F(DeviceBoot, DeviceThatStopsAnsweringIsReportedAndPickedUpLater)
{
  ASSERT_TRUE(boot_until_ready());
  cut_at_first_request_ = true;
  device_loop_.run([&] { device_->Reset(); });
  ASSERT_TRUE(wait_until([&] { return !bridge_->is_booted(); }));
  EXPECT_FALSE(supervise_until_booted(4s));
  ASSERT_EQ(messages_.size(), 1u);
  EXPECT_NE(messages_[0].find("still runs"), std::string::npos) << messages_[0];
  EXPECT_FALSE(bridge_->reset_heartbeat_lost());
  device_loop_.run([&] { device_chan_.open(ctrl_); });
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
}

// Without power for longer than all resets take; the first boot afterwards fails.
TEST_F(DeviceBoot, FailedBootAfterAPowerCutIsRepeated)
{
  ASSERT_TRUE(boot_until_ready());
  device_loop_.run([&] { device_chan_.close(); });
  ASSERT_TRUE(wait_until([&] { return bridge_->heartbeat_lost(); }));
  EXPECT_FALSE(supervise_until_booted(9s));
  ASSERT_FALSE(messages_.empty());
  EXPECT_NE(messages_.back().find("Giving up"), std::string::npos) << messages_.back();
  refused_writes_ = 1;
  start_device();
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_TRUE(configured());
}

namespace
{
struct Driver : ros2_canopen::node_interfaces::NodeCanopenBaseDriver<rclcpp::Node>
{
  using NodeCanopenBaseDriver::activated_;
  using NodeCanopenBaseDriver::bin_;
  using NodeCanopenBaseDriver::boot_timeout_ms_;
  using NodeCanopenBaseDriver::driver_;
  using NodeCanopenBaseDriver::eds_;
  using NodeCanopenBaseDriver::exec_;
  using NodeCanopenBaseDriver::lely_driver_;
  using NodeCanopenBaseDriver::master_;
  using NodeCanopenBaseDriver::nmt_listener;
  using NodeCanopenBaseDriver::node_id_;
  using NodeCanopenBaseDriver::NodeCanopenBaseDriver;
  using NodeCanopenBaseDriver::non_transmit_timeout_;
  using NodeCanopenBaseDriver::sdo_timeout_ms_;
};
}  // namespace

// Loads the driver as the device container does.
class DriverLoad : public DeviceBoot
{
protected:
  bool load()
  {
    rclcpp::init(0, nullptr);
    bool loaded = false;
    {
      rclcpp::Node node("drive");
      Driver driver(&node);
      driver.node_id_ = 2;
      driver.eds_ = device_eds_;
      driver.bin_ = bus_ + "/drive.bin";
      driver.exec_ = std::make_shared<lely::ev::Executor>(master_loop_.loop.get_executor());
      driver.master_ = master_;
      driver.non_transmit_timeout_ = 10s;
      driver.sdo_timeout_ms_ = 100;
      driver.boot_timeout_ms_ = static_cast<int>(boot_timeout_.count());
      try
      {
        driver.add_to_master();
        loaded = true;
      }
      catch (const std::exception & e)
      {
        std::cout << e.what() << std::endl;
      }
      std::atomic_store(&bridge_, driver.lely_driver_);  // TearDown() destroys it on the loop
      driver.driver_.reset();
      driver.lely_driver_.reset();
      driver.master_.reset();
    }
    rclcpp::shutdown();
    return loaded;
  }
};

// The first boot fails, and the reset for the second one waits in the master, which sends NMT
// commands at intervals of a second. Whatever is written before the reset arrives is lost.
class DriverLoadInhibit : public DriverLoad
{
protected:
  DriverLoadInhibit() { bus_ = "nmt_inhibit"; }
};

TEST_F(DriverLoadInhibit, RetryConfiguresTheDeviceAfterItsReset)
{
  master_loop_.run([&] { master_->SetTimeout(2s); });
  boot_timeout_ = 4s;
  refused_writes_ = 1;
  on_write_ = [this]
  {
    std::this_thread::sleep_for(400ms);  // until the driver is there
    restart_time_ = 300ms;
  };
  start();
  ASSERT_TRUE(load());
  EXPECT_TRUE(configured());
  const int resets = resets_;
  std::this_thread::sleep_for(1500ms);
  EXPECT_EQ(resets_, resets);
  EXPECT_TRUE(bridge_->is_booted());
  EXPECT_TRUE(configured());
}

// The boot from before the driver ends well, but the reset is still on its way.
TEST_F(DriverLoadInhibit, BootThatEndsBeforeTheResetDoesNotCount)
{
  std::promise<void> writing, go_on;
  on_write_ = [&]
  {
    writing.set_value();
    go_on.get_future().wait();
  };
  boot_timeout_ = 4s;
  start();
  writing.get_future().wait();
  create_bridge();
  const int resets = resets_;
  bridge_->reset_to_boot();
  go_on.set_value();
  EXPECT_TRUE(supervise_until_booted());
  EXPECT_GT(resets_, resets);
  EXPECT_TRUE(configured());
}

// The boot after the first reset never counts here, so it must not use up an attempt.
TEST_F(DriverLoad, BootThatFailedBeforeTheDriverLeavesThreeAttempts)
{
  refused_writes_ = 3;
  start();
  ASSERT_TRUE(wait_until([&] { return refused_writes_ == 2; }));
  std::this_thread::sleep_for(200ms);  // the end of that boot
  EXPECT_TRUE(load());
  EXPECT_EQ(refused_writes_, 0);
  EXPECT_TRUE(configured());
}

// The boot takes longer than one attempt. A reset would only start it again.
TEST_F(DriverLoad, SlowBootIsNotResetWhileTheDriverWaits)
{
  master_loop_.run(
    [&]
    {
      master_->SetTimeout(4s);
      master_->Reset();
    });
  on_write_ = [] { std::this_thread::sleep_for(2s); };
  auto started = std::async(
    std::launch::async,
    [this]
    {
      std::this_thread::sleep_for(500ms);  // the driver sees the boot-up message
      start_device();
    });
  EXPECT_TRUE(load());
  started.get();
  EXPECT_EQ(resets_, 1);  // from start_device()
  EXPECT_TRUE(configured());
}

TEST_F(DriverLoad, AbsentDeviceFailsWithinThreeBootTimeouts)
{
  master_loop_.run([&] { master_->Reset(); });
  const auto begin = std::chrono::steady_clock::now();
  EXPECT_FALSE(load());
  EXPECT_LT(std::chrono::steady_clock::now() - begin, 4 * boot_timeout_);
}

class DriverLoadNoBoot : public DriverLoad
{
protected:
  DriverLoadNoBoot() { bus_ = "no_boot"; }
};

// boot: false. The driver was always loaded without the device, which may come later.
TEST_F(DriverLoadNoBoot, AbsentDeviceTheMasterDoesNotBoot)
{
  master_loop_.run([&] { master_->Reset(); });
  EXPECT_TRUE(load());
}

// Nobody but the driver's own thread calls supervise_boot() here.
TEST_F(DeviceBoot, DriverSupervisesTheBoot)
{
  ASSERT_TRUE(boot_until_ready());
  rclcpp::init(0, nullptr);
  {
    rclcpp::Node node("drive");
    Driver driver(&node);
    driver.lely_driver_ = bridge_;
    driver.activated_ = true;
    std::thread listener([&] { driver.nmt_listener(); });
    refused_writes_ = 1;
    device_loop_.run([&] { device_->Reset(); });
    EXPECT_TRUE(wait_until([&] { return refused_writes_ == 0; }));
    EXPECT_TRUE(wait_until([&] { return bridge_->is_booted(); }));
    EXPECT_TRUE(configured());
    rclcpp::shutdown();
    listener.join();
    driver.lely_driver_.reset();
  }
}

// Options with which Lely resets the device in the boot itself, or does not configure it at all.
class DeviceBootOption : public DeviceBootWithHeartbeat,
                         public ::testing::WithParamInterface<const char *>
{
protected:
  DeviceBootOption() { bus_ = GetParam(); }
};

TEST_P(DeviceBootOption, RestartedDeviceIsBootedWithoutAnotherReset)
{
  ASSERT_TRUE(boot_until_ready());
  for (int i = 0; i < 2; ++i)
  {
    // The master sends the start command some time after the boot. With keep_alive, a device that
    // gets it after its restart would be operational, and the master then does not configure it.
    std::this_thread::sleep_for(200ms);
    const auto boots = bridge_->boots();
    device_loop_.run([&] { device_->Reset(); });
    ASSERT_TRUE(wait_until([&] { return bridge_->boots() > boots; }));
    std::this_thread::sleep_for(200ms);
    EXPECT_TRUE(supervise_until_booted());
    EXPECT_TRUE(bridge_->reset_heartbeat_lost());
    EXPECT_TRUE(bus_ == "no_boot" || configured());
  }
  EXPECT_TRUE(messages_.empty()) << messages_[0];
}

INSTANTIATE_TEST_SUITE_P(
  Bus, DeviceBootOption, ::testing::Values("plain", "restore", "keep_alive", "no_boot"),
  [](const auto & info) { return std::string(info.param); });
