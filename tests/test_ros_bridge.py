# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Check ROS arm command handling with the OpenArm models."""

from pathlib import Path
import unittest

import mujoco
import numpy as np

from openarm_mujoco.v2 import openarm_pedestal_xml
from openarm_mujoco.v2.ros_bridge import ArmSimulation, _arm_actuator


class ArmCommandTests(unittest.TestCase):
    """Run command validation independently of a ROS installation."""

    def test_command_updates_only_one_arm_and_preserves_targets_on_error(self):
        sim = ArmSimulation(openarm_pedestal_xml())
        expected = sim.data.ctrl.copy()
        goals = [100, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        for i, goal in enumerate(goals, start=1):
            actuator = sim.model.actuator(f"right_joint{i}_ctrl")
            expected[actuator.id] = np.clip(goal, *actuator.ctrlrange)
        sim.command("right", goals)
        np.testing.assert_array_equal(sim.data.ctrl, expected)

        for invalid in ([0] * 6, [0] * 6 + [np.nan]):
            with self.assertRaises(ValueError):
                sim.command("right", invalid)
            np.testing.assert_array_equal(sim.data.ctrl, expected)

    def test_torque_scenes_hold_clip_and_release_arm_commands(self):
        root = Path(__file__).resolve().parents[1]
        for scene in (
            "v2/pedestal/pedestal",
            "v1/pedestal/pedestal",
            "v1/single/single",
        ):
            with self.subTest(scene=scene):
                sim = ArmSimulation(root / f"{scene}_effort.xml")
                model, data = sim.model, sim.data
                self.assertEqual(sim.mode, "torque")
                sides = ("",) if "single" in scene else ("left", "right")
                self.assertEqual(tuple(sim.arms), sides)
                initial = data.ctrl.copy()
                for side in sides:
                    prefix = f"{side}_" if side else ""
                    ids = [
                        model.actuator(f"{prefix}joint{i}_ctrl").id for i in range(1, 8)
                    ]
                    dofs = [
                        model.joint(f"openarm_{prefix}joint{i}").dofadr[0]
                        for i in range(1, 8)
                    ]
                    np.testing.assert_array_equal(initial[ids], np.zeros(7))
                    for sign in (1, -1, 0):
                        sim.command(side, np.full(7, 100 * sign))
                        mujoco.mj_step(model, data, nstep=3)
                        expected = sign * np.array([40, 40, 27, 27, 7, 7, 7])
                        np.testing.assert_allclose(data.qfrc_actuator[dofs], expected)
                        np.testing.assert_allclose(data.ctrl[ids], expected)
                np.testing.assert_array_equal(data.ctrl, initial)

    def test_position_commands_use_only_enabled_actuator_ctrlrange(self):
        model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <compiler angle="radian"/>
              <worldbody><body><joint name="j" range="-1 1"/>
                <geom type="sphere" size="0.1"/>
              </body></worldbody>
              <actuator><position joint="j" ctrlrange="-2 3"/></actuator>
            </mujoco>
        """)
        self.assertEqual(_arm_actuator(model, "j"), (0, "position", -2, 3))
        model.actuator_ctrllimited[0] = False
        self.assertEqual(_arm_actuator(model, "j"), (0, "position", -np.inf, np.inf))

    def test_torque_commands_use_only_enabled_actuator_ctrlrange(self):
        model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <worldbody><body><joint name="j" range="-1 1" actuatorfrcrange="-6 8"/>
                <geom type="sphere" size="0.1"/>
              </body></worldbody>
              <actuator><motor joint="j" ctrlrange="-9 10" forcerange="-7 4"/></actuator>
            </mujoco>
        """)
        self.assertEqual(_arm_actuator(model, "j"), (0, "torque", -9, 10))
        data = mujoco.MjData(model)
        for command, actuator_force, joint_torque in ((10, 4, 4), (-9, -7, -6)):
            data.ctrl[0] = command
            mujoco.mj_forward(model, data)
            self.assertEqual(data.ctrl[0], command)
            self.assertEqual(data.actuator_force[0], actuator_force)
            self.assertEqual(data.qfrc_actuator[0], joint_torque)
        model.actuator_ctrllimited[0] = False
        self.assertEqual(_arm_actuator(model, "j"), (0, "torque", -np.inf, np.inf))
