# MuJoCo Description Files (MJCF) for OpenArm
MuJoCo models for the OpenArm V2 and V1 robots, with position and torque control scenes.
The repository also includes the earlier v0.3 models.

**[Try the V2 robot in your browser](https://enactic.github.io/openarm_mujoco/)** with keyboard or WebXR controls.
See the [Web guide](web/README.md) for key bindings and local hosting.

<img height="546" alt="OpenArm V2 dual-arm robot" src="media/v2.png" />

## Run the V2 Cell locally

With Python 3.10 or later, install the package and launch the viewer:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install openarm-mujoco
openarm-mujoco-launch
```

The default scene is the V2 Cell. Use `--walls` to enable its enclosure collisions
or `--no-sheet` to hide the white sheet while keeping its collision surface.

## Choose a scene

PyPI installs the V2 assets. For V1 and v0.3, use a source checkout.
The following paths are relative to the repository root.

| Model | Position control | Direct arm torque |
| --- | --- | --- |
| V2 Cell | [cell.xml](v2/cell/cell.xml) | — |
| V2 pedestal | [pedestal.xml](v2/pedestal/pedestal.xml) | [pedestal_effort.xml](v2/pedestal/pedestal_effort.xml) |
| V2 standalone dual arm | [bimanual.xml](v2/bimanual/bimanual.xml) | — |
| V1 pedestal | [pedestal.xml](v1/pedestal/pedestal.xml) | [pedestal_effort.xml](v1/pedestal/pedestal_effort.xml) |
| V1 single arm | [single.xml](v1/single/single.xml) | [single_effort.xml](v1/single/single_effort.xml) |

To run a scene from a checkout using [uv](https://docs.astral.sh/uv/getting-started/installation/):

```bash
uv sync
uv run openarm-mujoco-launch v1/pedestal/pedestal.xml
```

The legacy [V1 bimanual entry](v1/openarm_bimanual.xml) opens the floorless dual-arm model used in older tutorials. The V1 pedestal command above adds a floor and lights.

The `_effort.xml` scenes accept arm torque in N·m and gripper position targets.
For a custom scene, see how the pedestal entries above include their actuators.
Task scenes are grouped under [Cell](v2/cell/task_scenes/) and [pedestal](v2/pedestal/task_scenes/).
For the standalone dual arm, you can also load its MJCF directly in MuJoCo.
The installed Python helper `openarm_mujoco.v2.openarm_bimanual_xml()` resolves its path.

## Optional ROS 2 topic control

The [ROS 2 example](example/ros_bridge.py) provides topic control for a local MuJoCo simulation.
Integration of the official [mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control) plugin in the [openarm_ros2](https://github.com/enactic/openarm_ros2) repository is under development.

From the repository root, choose one of these options.

- **Existing ROS 2 environment.** Use the Python environment that provides your ROS dependencies.

  ```bash
  # To reuse Ubuntu's ROS 2 bindings in a compatible Python environment (Jazzy example):
  # source /opt/ros/jazzy/setup.bash
  python -m pip install .
  python example/ros_bridge.py
  ```

- **Standalone venv.** In a shell without system ROS sourced, reuse the `.venv` from the local installation above.
  The `ros2` extra installs compatible [community ROS 2 wheels](https://github.com/ycheng517/ros-python-wheels) and Fast DDS without pinning a ROS distribution or package versions.

  ```bash
  source .venv/bin/activate
  python -m pip install '.[ros2]'
  python example/ros_bridge.py
  ```

- **With uv.** In a shell without system ROS sourced, use the project environment. This command installs the ROS 2 extra and starts the example:

  ```bash
  uv run --extra ros2 python example/ros_bridge.py
  ```

These commands open the V2 pedestal viewer. To use another [scene](#choose-a-scene), pass its XML path. For example:

```bash
python example/ros_bridge.py v2/pedestal/pedestal_effort.xml --headless
```

Publish a `std_msgs/msg/Float64MultiArray` with seven values in J1–J7 order. The scene's actuators select the command topic:

| Mode | Dual arm (SIDE = left or right) | V1 single arm | Units |
| --- | --- | --- | --- |
| Position | `SIDE_forward_position_controller/commands` | `forward_position_controller/commands` | rad |
| Torque | `SIDE_forward_torque_controller/commands` | `forward_torque_controller/commands` | N·m |

Each arm holds its last command. Position and torque commands use only the actuator's enabled `ctrlrange`. MuJoCo applies force limits during simulation. The grippers hold their initial targets.
Torque scenes start at zero arm torque and move under gravity. Send seven zeros to release torque. The caller supplies any PD or gravity compensation.

`joint_states` reports simulated position, velocity and actuator effort at 100 Hz of simulation time by default (`--state-rate HZ`).
The node publishes `/clock` each physics step. Set `use_sim_time:=true` on consumers, or pass `--no-publish-clock` if another node supplies the clock.

## View collisions in the native viewer

Under **Group Enable → Geom groups**, enable the collision group for the part you want to inspect.
Toggle its visual group to see the collisions underneath.

| Part | Visual group | Collision group |
| --- | --- | --- |
| Robot arms and grippers | 2 | 3 |
| Cell enclosure and lift structure | 1 | 4 |

Enable **Rendering → Model Elements → Convex Hull** to see the hulls used for mesh contacts.

## Related links

- 📚 Read the [documentation](https://docs.openarm.dev/simulation/mujoco)
- 💬 Join the community on [Discord](https://discord.gg/FsZaZ4z3We)
- 📬 Contact us through <openarm@enactic.ai>

## Pull request and preview

To publish a preview from your fork, select **GitHub Actions** in **Settings → Pages**.
Under **Settings → Environments → github-pages**, allow deployments from the branch you push.
Open `https://YOUR_GITHUB_ACCOUNT.github.io/openarm_mujoco/` after the Pages deployment succeeds.
This URL shows the latest deployment from that fork.

For test commands and patch submissions, see [Contributing](CONTRIBUTING.md).

## License

Licensed under the Apache License 2.0. See `LICENSE` for details.

Copyright 2025 Enactic, Inc.

## Code of Conduct

All participation in the OpenArm project is governed by our
[Code of Conduct](CODE_OF_CONDUCT.md).
