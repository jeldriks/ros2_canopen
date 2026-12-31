#    Copyright 2026 ROS-Industrial
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

"""Switching cyclic modes must not act on the target left over from the last time.

A target object (0x607A, 0x60FF) keeps its value while another mode runs, and the
drive acts on it as soon as it enters that mode again, or is enabled in it again
(init after a fault enables the drive in the mode it was left in). The fake slave does what a
drive does: CSP moves to 0x607A, CSV integrates 0x60FF. Positions and velocities
are compared in device units; the driver scales targets by 1000.
"""

import os
import threading
import time
import unittest

from ament_index_python import get_package_share_directory
from canopen_interfaces.srv import COTargetDouble, CORead, COWrite
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import pytest
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

DEVICE = "/test1/cia402_device_1/"
POSITION_LIMITS = 0x607D
TARGET_POSITION = 0x607A
TARGET_VELOCITY = 0x60FF
SLAVE = "/cia402_node_1/"


@pytest.mark.rostest
def generate_test_description():
    setup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("canopen_tests"), "launch", "cia402_setup.launch.py"
            )
        )
    )
    return LaunchDescription([setup, launch_testing.actions.ReadyToTest()]), {}


class Device:
    """The 402 driver's services; positions in device units from joint_states."""

    def __init__(self, node):
        self.node = node
        self.joint_state = None
        node.create_subscription(JointState, DEVICE + "joint_states", self.on_joint_state, 10)

    def on_joint_state(self, msg):
        self.joint_state = msg

    def call(self, name, srv_type, request, timeout=5.0, attempts=2):
        if not name.startswith("/"):
            name = DEVICE + name
        client = self.node.create_client(srv_type, name)
        assert client.wait_for_service(timeout_sec=30.0), f"{name} not available"
        try:
            for _ in range(attempts):
                future = client.call_async(request)
                deadline = time.monotonic() + timeout
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.01)
                if future.done():
                    return future.result()
            raise AssertionError(f"{name} timed out")
        finally:
            self.node.destroy_client(client)

    def wait_ready(self, timeout=30.0):
        # the driver answers SDO requests only once the slave has booted; position() also
        # needs its first joint_states message
        deadline = time.monotonic() + timeout
        request = CORead.Request(index=0x6041, subindex=0)
        while True:
            try:
                if (
                    self.call("sdo_read", CORead, request, timeout=2.0, attempts=1).success
                    and self.joint_state is not None
                ):
                    return
            except AssertionError:  # an SDO request during boot can time out
                pass
            assert time.monotonic() < deadline, "driver not active"
            time.sleep(0.5)

    def trigger(self, name):
        assert self.call(name, Trigger, Trigger.Request()).success, f"{name} failed"

    def target(self, value):
        assert self.call("target", COTargetDouble, COTargetDouble.Request(target=value)).success

    def sdo_read(self, index, subindex):
        # the fake slave answers late now and then (SDO timeout 20 ms), e.g. right after
        # init while it leaves homing: retry with a pause
        for _ in range(5):
            result = self.call("sdo_read", CORead, CORead.Request(index=index, subindex=subindex))
            if result.success:
                return result.data
            time.sleep(0.2)
        raise AssertionError(f"sdo_read {index:#x} failed")

    def sdo_write(self, index, subindex, value):
        request = COWrite.Request(index=index, subindex=subindex, data=value & 0xFFFFFFFF)
        assert self.call("sdo_write", COWrite, request).success

    def position(self):
        # the driver scales device units by 0.001
        return round(self.joint_state.position[0] * 1000.0)

    def wait_position(self, expected, timeout=5.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.position()
            if last == expected:
                return
            time.sleep(0.02)
        raise AssertionError(f"position {last} != {expected} after {timeout} s")

    def travel(self, seconds):
        start = self.position()
        time.sleep(seconds)
        return self.position() - start


class TestModeSwitch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("test_fake_cia402_mode_switch")
        cls.ok = True
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()
        cls.dev = Device(cls.node)
        cls.dev.wait_ready()

    @classmethod
    def spin(cls):
        while cls.ok:
            rclpy.spin_once(cls.node, timeout_sec=0.05)

    @classmethod
    def tearDownClass(cls):
        cls.ok = False
        cls.thread.join()
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_1_csp_holds_after_velocity_mode(self):
        # 0/0 disables the software limits; limits are read on mode entry
        self.dev.sdo_write(POSITION_LIMITS, 1, 0)
        self.dev.sdo_write(POSITION_LIMITS, 2, 0)
        self.dev.trigger("init")
        self.dev.trigger("cyclic_position_mode")
        self.dev.target(0.1)
        self.dev.wait_position(100)
        # jog away in CSV; 0x607A still holds 100
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.target(0.1)
        time.sleep(1.0)
        self.dev.target(0.0)
        time.sleep(0.3)
        here = self.dev.position()
        self.assertGreater(here, 150)
        # no new target yet: the drive must hold, not return to 100
        self.dev.trigger("cyclic_position_mode")
        time.sleep(0.5)
        self.assertAlmostEqual(self.dev.position(), here, delta=1)

    def test_2_csv_stands_still_after_position_mode(self):
        # leave CSV while moving: 0x60FF still holds 50 units/s
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.target(0.05)
        time.sleep(0.5)
        self.dev.trigger("cyclic_position_mode")
        time.sleep(0.3)
        # no new target yet: the drive must stand still, not resume at 50 units/s
        self.dev.trigger("cyclic_velocity_mode")
        time.sleep(0.3)
        self.assertEqual(self.dev.travel(1.0), 0)

    def test_3_init_after_a_fault_holds_in_the_mode_left_in(self):
        # a slow interpolation period (read on mode entry), so the fault stops a move halfway
        self.dev.sdo_write(0x60C2, 1, 250)
        self.dev.trigger("cyclic_position_mode")
        start = self.dev.position()
        self.dev.target((start + 300) / 1000.0)
        time.sleep(0.1)
        # a fault (motor power cut) stops the axis short of its target, CSP stays selected
        self.dev.trigger(SLAVE + "inject_fault")
        time.sleep(0.3)
        here = self.dev.position()
        self.assertLess(here, start + 250, "setup: the fault must stop the move short")
        # init enables the drive in CSP before it switches to homing: the drive must hold
        # where it is, not finish the move to the last target
        self.dev.trigger("init")
        self.assertEqual(self.dev.sdo_read(TARGET_POSITION, 0), here & 0xFFFFFFFF)

    def test_4_enable_leaves_a_running_drive_alone(self):
        # enable on an enabled drive switches nothing on: it must not stop the axis
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.target(0.5)
        time.sleep(0.3)
        self.dev.trigger("enable")
        self.assertGreater(self.dev.travel(0.5), 200)

    def test_5_mode_switch_from_disabled_holds(self):
        # disable while moving in CSV (left running by test_4): 0x60FF still holds 1000 units/s
        self.dev.target(1.0)
        time.sleep(0.5)
        self.dev.trigger("disable")
        time.sleep(0.3)
        here = self.dev.position()
        # the switch enables the drive in CSV before it selects CSP: it must stand still
        self.dev.trigger("cyclic_position_mode")
        time.sleep(0.3)
        self.assertAlmostEqual(self.dev.position(), here, delta=1)

    def test_6_switching_to_csp_while_moving_stops_the_old_motion(self):
        # the drive stays in CSV until 0x6061 shows CSP, and halt is optional in csv
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.target(0.5)
        time.sleep(0.3)
        self.dev.trigger("cyclic_position_mode")
        time.sleep(0.5)
        # the old target is cleared, so the drive cannot run on in CSV during the switch
        self.assertEqual(self.dev.sdo_read(TARGET_VELOCITY, 0), 0)
        self.assertEqual(self.dev.travel(0.5), 0)

    def test_7_leaving_csp_while_moving_keeps_the_last_demand(self):
        # a slow interpolation period (read on mode entry), so the switch comes mid-move
        self.dev.sdo_write(0x60C2, 1, 250)
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.trigger("cyclic_position_mode")
        demand = self.dev.position() + 300
        self.dev.target(demand / 1000.0)
        time.sleep(0.1)
        # the last demand already stops the axis; 0x607A := 0x6064 would pull it back by the
        # following error
        self.dev.trigger("cyclic_velocity_mode")
        self.assertEqual(self.dev.sdo_read(TARGET_POSITION, 0), demand & 0xFFFFFFFF)

    def test_8_switching_into_the_current_mode_succeeds(self):
        # a ros2_control controller deactivated and activated again on the same command
        # interface asks for the mode the drive is already in
        self.dev.trigger("cyclic_position_mode")
        deadline = time.monotonic() + 10.0
        while self.dev.travel(0.3) != 0:  # test_7's move may still be settling
            self.assertLess(time.monotonic(), deadline, "setup: the drive does not settle")
        here = self.dev.position()
        self.dev.trigger("cyclic_position_mode")
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.trigger("cyclic_velocity_mode")
        self.assertEqual(self.dev.travel(0.5), 0)
        self.assertAlmostEqual(self.dev.position(), here, delta=1)

    def test_9_every_init_homes_again(self):
        # a homed drive shows "homing attained" as soon as it is back in homing mode
        for method in (35, 1):  # takes the position at once; moves, so it clears the bit
            self.dev.sdo_write(0x6098, 0, method)
            for _ in range(2):
                self.dev.trigger("cyclic_position_mode")
                self.dev.target(0.1)
                self.dev.wait_position(100)
                self.dev.trigger("disable")
                self.dev.trigger("init")
                self.dev.wait_position(0)

    def leave_zero(self, method):
        self.dev.sdo_write(0x6098, 0, method)
        self.dev.trigger("cyclic_position_mode")
        self.dev.target(0.1)
        self.dev.wait_position(100)

    def test_a_homing_that_shows_no_start_fails(self, proc_output):
        # "homing attained" of the homing before stays set: that is no new reference
        self.leave_zero(-1)
        self.dev.trigger("disable")
        self.assertFalse(self.dev.call("init", Trigger, Trigger.Request()).success)
        proc_output.assertWaitFor("homing did not start", timeout=5.0, stream="stdout")
        self.assertEqual(self.dev.position(), 100)

    def test_b_homing_with_motion_may_start_late(self):
        # "homing attained" of the homing before stays set for 500 ms (slow SYNC, brake): to give
        # up earlier would drop the start bit and end the motion without a new reference
        late = SLAVE + "late_homing_status"
        self.leave_zero(17)
        self.assertTrue(self.dev.call(late, SetBool, SetBool.Request(data=True)).success)
        self.dev.trigger("disable")
        self.dev.trigger("init")
        self.dev.wait_position(0)
        self.assertTrue(self.dev.call(late, SetBool, SetBool.Request(data=False)).success)

    def test_c_homing_that_ends_in_a_fault_fails(self):
        # the drive keeps "homing attained" of the homing before, but took no new reference
        fault = SLAVE + "fault_at_homing"
        self.leave_zero(35)
        self.assertTrue(self.dev.call(fault, SetBool, SetBool.Request(data=True)).success)
        self.dev.trigger("disable")
        self.assertFalse(self.dev.call("init", Trigger, Trigger.Request()).success)
        self.assertEqual(self.dev.position(), 100)
        self.assertTrue(self.dev.call(fault, SetBool, SetBool.Request(data=False)).success)
        # the drive is still in homing mode: recover enables it, but must not start a homing
        self.dev.trigger("recover")
        time.sleep(0.5)
        self.assertEqual(self.dev.position(), 100)
        self.dev.trigger("disable")
        self.dev.trigger("init")
        self.dev.wait_position(0)
