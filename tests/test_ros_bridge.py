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

"""Check arm command handling without a ROS installation."""

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import mujoco
import numpy as np

from openarm_mujoco.v2 import openarm_pedestal_xml
from openarm_mujoco.v2.ros_bridge import ArmSimulation


class ArmCommandTests(unittest.TestCase):
    def test_position_commands_only_update_the_selected_arm(self):
        sim = ArmSimulation(openarm_pedestal_xml())
        self.assertEqual(sim.mode, "position")
        goals = [100, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        ids = [sim.model.actuator(f"right_joint{i}_ctrl").id for i in range(1, 8)]
        expected = sim.data.ctrl.copy()
        expected[ids] = np.clip(goals, *sim.model.actuator_ctrlrange[ids].T)
        sim.command("right", goals)
        np.testing.assert_array_equal(sim.data.ctrl, expected)

        for invalid in ([0] * 6, [0] * 6 + [np.nan]):
            with self.assertRaises(ValueError):
                sim.command("right", invalid)
            np.testing.assert_array_equal(sim.data.ctrl, expected)

    def test_torque_commands_on_shipped_scenes(self):
        root = Path(__file__).resolve().parents[1]
        for path, sides in (
            ("v1/single/single_effort.xml", [""]),
            ("v1/pedestal/pedestal_effort.xml", ["left", "right"]),
            ("v2/pedestal/pedestal_effort.xml", ["left", "right"]),
        ):
            with self.subTest(scene=path):
                sim = ArmSimulation(root / path)
                self.assertEqual(sim.mode, "torque")
                self.assertCountEqual(sim.arms, sides)
                model, data = sim.model, sim.data
                expected = data.ctrl.copy()
                for side in sides:
                    prefix = f"{side}_" if side else ""
                    ids = [
                        model.actuator(f"{prefix}joint{i}_ctrl").id for i in range(1, 8)
                    ]
                    dofs = model.jnt_dofadr[model.actuator_trnid[ids, 0]]
                    np.testing.assert_array_equal(data.ctrl[ids], np.zeros(7))
                    for sign in (1, -1, 0):
                        goals = sign * np.array([100, 1, 100, 2, 100, 3, 4])
                        expected[ids] = np.clip(goals, *model.actuator_ctrlrange[ids].T)
                        sim.command(side, goals)
                        mujoco.mj_step(model, data, nstep=3)
                        np.testing.assert_array_equal(data.ctrl, expected)
                        np.testing.assert_allclose(
                            data.qfrc_actuator[dofs], expected[ids]
                        )

    def test_commands_use_only_enabled_actuator_ctrlrange(self):
        # Joint travel and output force bounds are deliberately tighter than the inputs.
        bodies = "".join(
            f'<body><joint name="openarm_joint{i}"/><geom size=".1"/></body>'
            for i in range(1, 8)
        )
        with TemporaryDirectory() as directory:
            path = Path(directory) / "arm.xml"
            for tag in ("position", "motor"):
                with self.subTest(actuator=tag):
                    actuators = "".join(
                        f'<{tag} joint="openarm_joint{i}" ctrllimited="{str(i != 2).lower()}" '
                        'ctrlrange="-9 10" forcerange="-7 4"/>'
                        for i in range(1, 8)
                    )
                    path.write_text(
                        '<mujoco><compiler angle="radian"/><default>'
                        '<joint range="-1 1" actuatorfrcrange="-6 8"/></default>'
                        f"<worldbody>{bodies}</worldbody><actuator>{actuators}</actuator></mujoco>"
                    )
                    sim = ArmSimulation(path)
                    sim.command("", [-12, 12, 12, 8, 0, 1, 2])
                    np.testing.assert_array_equal(
                        sim.data.ctrl, [-9, 12, 10, 8, 0, 1, 2]
                    )
                    if tag == "motor":
                        mujoco.mj_forward(sim.model, sim.data)
                        msg = sim.joint_state(
                            SimpleNamespace(header=SimpleNamespace()), stamp=123
                        )
                        self.assertEqual(msg.header.stamp, 123)
                        self.assertEqual(
                            msg.name, [f"openarm_joint{i}" for i in range(1, 8)]
                        )
                        self.assertEqual(msg.effort, [-6, 4, 4, 4, 0, 1, 2])
