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

"""Launch MuJoCo Simulator."""

import argparse
import os
import sys

import mujoco
import mujoco.viewer

import time
import openarm_mujoco.v2 as openarm_mujoco

_DEFAULT_SCENE = openarm_mujoco.openarm_cell_xml()


def is_position_servo(model, i):
    """Identify joint position servos, excluding integrated velocity actuators."""
    gain = model.actuator_gainprm[i, 0]
    return (
        model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT
        and model.actuator_dyntype[i] != mujoco.mjtDyn.mjDYN_INTEGRATOR
        and model.actuator_gaintype[i] == mujoco.mjtGain.mjGAIN_FIXED
        and model.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_AFFINE
        and gain > 0
        and model.actuator_biasprm[i, 1] == -gain
    )


def initialize_pose(model, data, keyframe):
    """Load the initial pose and set position servos to the initial joint positions."""
    key_name = keyframe if keyframe is not None else "home"
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, key_name)
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    elif keyframe is not None:
        raise ValueError(f"keyframe '{key_name}' not found in model.")

    # Position servo targets are expressed in actuator length, including gear.
    mujoco.mj_fwdPosition(model, data)
    for i in range(model.nu):
        if is_position_servo(model, i):
            data.ctrl[i] = data.actuator_length[i]
    mujoco.mj_forward(model, data)


def main() -> int:
    """Launch MuJoCo simulator."""
    parser = argparse.ArgumentParser(description="Open a MuJoCo XML in the viewer.")
    parser.add_argument(
        "xml",
        nargs="?",
        default=_DEFAULT_SCENE,
        help=f"Path to MJCF (.xml) file (default: {_DEFAULT_SCENE})",
    )
    parser.add_argument(
        "--keyframe",
        "-k",
        help="Initial keyframe (default: home if present, otherwise the model pose)",
    )
    parser.add_argument(
        "--static",
        action="store_true",
        help="Freeze simulation (mj_forward only, no physics stepping)",
    )
    parser.add_argument(
        "--walls",
        action="store_true",
        help="Enable collision walls (default: OFF)",
    )
    parser.add_argument(
        "--no-sheet",
        action="store_true",
        help="Hide sheet mesh",
    )
    args = parser.parse_args()

    xml_path = args.xml

    if not xml_path.lower().endswith(".xml"):
        print(f"Error: expected an .xml file, got: {xml_path}", file=sys.stderr)
        sys.exit(2)

    if not os.path.exists(xml_path):
        print(f"Error: file not found: {xml_path}", file=sys.stderr)
        sys.exit(2)

    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)

    try:
        initialize_pose(model, data, args.keyframe)
    except ValueError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 2

    if not args.walls:
        wall_names = [
            "cell_left_wall_col",
            "cell_right_wall_col",
            "cell_front_wall_col",
            "cell_roof_col",
            "cell_rail_col1",
            "cell_rail_col2",
        ]

        for geom_id in range(model.ngeom):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
            if name and any(
                name == wall or name.startswith(f"{wall}_") for wall in wall_names
            ):
                # Disable collision
                model.geom_contype[geom_id] = 0
                model.geom_conaffinity[geom_id] = 0

    if args.no_sheet:
        sheet_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "sheet")
        if sheet_id != -1:
            model.geom_rgba[sheet_id][3] = 0.0

    if not args.static:
        # MuJoCo owns the physics thread and real-time pacing in managed mode.
        mujoco.viewer.launch(model, data)
        return 0

    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = model.stat.center
            viewer.cam.distance = model.stat.extent
            viewer.cam.azimuth = model.vis.global_.azimuth
            viewer.cam.elevation = model.vis.global_.elevation
        while viewer.is_running():
            frame_start = time.perf_counter()
            mujoco.mj_forward(model, data)
            viewer.sync()
            remaining = 1.0 / 60.0 - (time.perf_counter() - frame_start)
            if remaining > 0:
                time.sleep(remaining)
    return 0


if __name__ == "__main__":
    main()
