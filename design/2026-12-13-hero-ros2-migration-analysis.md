# HERO on ROS 2 Jazzy: remaining packages and hero_bringup analysis

Date: 2026-12-13, progress updated 2026-12-27. Status: analysis, no decisions recorded yet.

## Open decisions

| # | Decision | Recommendation | Details |
| --- | --- | --- | --- |
| 1 | Namespaces: where Toyota's stack and the TU/e nodes live | Toyota unmodified at root, TU/e under `/hero`, Toyota names configured in `hero_skills/hero.py` | Part 2, decision 1 |
| 2 | Robot service: Toyota's as-is, a thin subclass, or a fork | Subclass `HsrbRobotService`, override `launch_nodes`; upstream a stereo-camera switch | Part 2, decision 2 |
| 3 | Executive layer: port the smach fork, use upstream smach, BehaviorTree.CPP or Yasmin | Still deferred; note that upstream smach and smach_ros are now Jazzy apt binaries | Part 1, "Not a port" |
| 4 | Middleware between hero1, hero2 and the laptops | DDS discovery server or `rmw_zenoh`; not yet evaluated | Part 2, other open items |
| 5 | `hero_bridge` `plan_node`, which uses the deprecated `ed_tmc_collision_msgs` | Drop it or move to Toyota's `tmc_collision_environment` | Part 1, "Not a port" |
| 6 | Impedance control and trajectory filter have no ROS 2 version | Check whether `manipulation_bridge.launch` is the only user, then drop or replace | Part 2, file-by-file plan |
| 7 | Which odometry topic is `base/measurements` (Toyota uses `switched_odom` on the robot, `odom` in sim) | Pick one topic that is identical in sim and real | Part 2, point 6 |
| 8 | 24 state-machine launch files | One parametrised `state_machine.launch.py challenge:=...` | Part 2, file-by-file plan |

Still to verify on the robot: whether `tmc_talk_hoya_py` needs a proprietary TTS engine, and
whether `hsrb_power_ecu` makes `battery_conversion_node` obsolete.

## Progress (2026-12-27)

Parts 1 and 2 are the analysis of 2026-12-13 and are left as they were. This section records what
happened since.

Migrated, with the package and its tue-env target on `master`:

| Package(s) | Package PR | Target PRs |
| --- | --- | --- |
| `tue_msgs`, now `tue_interfaces` | [tue_msgs#13](https://github.com/tue-robotics/tue_msgs/pull/13) | [#613](https://github.com/tue-robotics/tue-env-targets/pull/613), [#614](https://github.com/tue-robotics/tue-env-targets/pull/614) |
| `grammar_parser` | [grammar_parser#47](https://github.com/tue-robotics/grammar_parser/pull/47) | [#617](https://github.com/tue-robotics/tue-env-targets/pull/617) |
| `head_ref_msgs`, now `head_ref_interfaces`, and `head_ref` | [head_ref#29](https://github.com/tue-robotics/head_ref/pull/29) | [#615](https://github.com/tue-robotics/tue-env-targets/pull/615), [#616](https://github.com/tue-robotics/tue-env-targets/pull/616) |
| `text_to_speech`, split off `text_to_speech_interfaces` | [text_to_speech#27](https://github.com/tue-robotics/text_to_speech/pull/27), refactor [#24](https://github.com/tue-robotics/text_to_speech/pull/24) | [#618](https://github.com/tue-robotics/tue-env-targets/pull/618), [#619](https://github.com/tue-robotics/tue-env-targets/pull/619), [#620](https://github.com/tue-robotics/tue-env-targets/pull/620) |
| `depthimage_to_navscan`, `depthimage_to_navscan_rgbd` | [depthimage_to_navscan#21](https://github.com/tue-robotics/depthimage_to_navscan/pull/21) | [#623](https://github.com/tue-robotics/tue-env-targets/pull/623) |

`rgbd` was already on ament. [rgbd#92](https://github.com/tue-robotics/rgbd/pull/92) keeps the
`rgbd::RosToRGBDComponent` that Part 2 relies on and adds the `ros_to_rgbd` executable for it.

In progress:

| Package(s) | Package PR | Target PRs |
| --- | --- | --- |
| `telegram_ros`, split off `telegram_ros_interfaces` | [telegram_ros#46](https://github.com/tue-robotics/telegram_ros/pull/46) (merged) | [#625](https://github.com/tue-robotics/tue-env-targets/pull/625) (merged), [#627](https://github.com/tue-robotics/tue-env-targets/pull/627) |
| `node_alive`, split off `node_alive_interfaces` | [node_alive#19](https://github.com/tue-robotics/node_alive/pull/19) | [#621](https://github.com/tue-robotics/tue-env-targets/pull/621) (merged), [#622](https://github.com/tue-robotics/tue-env-targets/pull/622) |
| `hmi_msgs`, now `hmi_interfaces`, and `hmi` | [hmi#57](https://github.com/tue-robotics/hmi/pull/57) | [#624](https://github.com/tue-robotics/tue-env-targets/pull/624) (merged), [#626](https://github.com/tue-robotics/tue-env-targets/pull/626) |
| `image_recognition` (11 packages) | [image_recognition#303](https://github.com/tue-robotics/image_recognition/pull/303) | [#609](https://github.com/tue-robotics/tue-env-targets/pull/609) |
| `people_recognition` (4 packages) | [people_recognition#71](https://github.com/tue-robotics/people_recognition/pull/71) | none yet |

The script rerun on tue-env-targets `master` (`5b529ef3`) gives 342 targets, 42 git packages on
ament and **82 still catkin**. 18 of those 82 have a migration branch. The script reads each
`package.xml` at today's branch tips, so rerunning it on `fb6f97e` also gives 82 catkin rather than
the 90 below.

With the drop and replace decisions below left out, the new layer 0, the packages that can be ported
now, is: `action_server_msgs`, `bmm_ros`, `dragonfly_speech_recognition`, `ed_navigation_msgs`,
`ed_people_recognition_msgs`, `ed_perception_models`, `ed_perception_msgs`, `ed_robocup_msgs`,
`ed_sensor_integration_msgs`, `hero_description`, `picovoice_msgs`, `robocup_knowledge` (13
dependents), `test_tools`, `topological_action_planner_msgs`, `tue_manipulation_msgs`. `hero_bridge`
moved from layer 2 to layer 1, but it still waits for the HSR ROS 2 targets.

## Part 1: what is left to migrate

### Method

The tree is walked from the robot and dev-PC targets `hero1`, `hero2` and `hero-dev-full`. Targets
come from tue-env-targets `master` (`fb6f97e`). Each `ros` target is resolved to its Jazzy source,
the same way `tue-install` does, and its `package.xml` dependencies are followed (`test_depend`
included, as `TUE_ENV_INSTALL_TEST_DEPEND=true`). A package counts as migrated when its
Jazzy-resolved `package.xml` uses `ament_*`. The script is
[`2026-12-13-hero-ros2-migration-walk.py`](2026-12-13-hero-ros2-migration-walk.py), next to this
document; its docstring shows how to run it.

Result: **337 targets**. Of those, 96 are apt packages, 35 git packages are already on ament, and
**90 git packages are still catkin**.

Caveat: this graph only sees `package.xml`. Runtime deps that are only named in launch files (for
example `hero_bringup` launching `laser_filters`, `rgbd`, `head_ref` and `test_tools`) show up only
because the `hero1`/`hero2` targets list them. `hero_bringup/package.xml` is incomplete; the port
should fix that.

### Not a port: drop, replace or decide (16 packages)

| Package(s) | Action |
| --- | --- |
| `catkin_lint_cmake` | Drop. 23 packages list it as a test_depend; each port replaces it with `ament_cmake_lint_cmake`. |
| `tue_filesystem` | Drop. Replaced by `std::filesystem` (used by `ed_sensor_integration`, `ed_perception`). |
| `ed_msgs` | Already `ed_interfaces`. ROS 1 dependents just rename. |
| `navigation` fork: `voxel_grid`, `costmap_2d`, `nav_core`, `base_local_planner`, `dwa_local_planner`; `cb_base_navigation`, `cb_base_navigation_msgs` | Replace with Nav2 (see the Nav2 design in [tue_docs#11](https://github.com/tue-robotics/tue_docs/pull/11)). |
| `gmapping` (apt `slam-gmapping`) | Replace with `slam_toolbox` (apt; Toyota's `hsrb_mapping` already has an HSR config). |
| `executive_smach` fork: `smach`, `smach_msgs`, `smach_ros` | Open executive decision. **New input:** `ros-jazzy-smach`, `ros-jazzy-smach-ros` and `ros-jazzy-executive-smach` are now apt binaries, so "keep smach" may just mean "use upstream" with no fork to port. |
| `ed_tmc_collision(_msgs)` | Deprecated for ROS 2 (ed_tmc_collision#8). The target has `default: source: null`, but **`hero_bridge` still depends on `ed_tmc_collision_msgs`** (its `plan_node`). |

In progress: `image_recognition` (11 packages), PR image_recognition#303 plus tue-env-targets#609.

### Migration order (packages to port, with the decisions above applied)

"Leaf" means every dependency is already ROS 2, in apt, or covered by the table above.

**Layer 0, the leaves (can start now):**
`action_server_msgs`, `bmm_ros`, `depthimage_to_navscan`, `ed_navigation_msgs`,
`ed_people_recognition_msgs`, `ed_perception_models`, `ed_perception_msgs`, `ed_robocup_msgs`,
`ed_sensor_integration_msgs`, `grammar_parser`, `head_ref_msgs`, `hero_description`, `hmi_msgs`,
`node_alive`, `people_recognition_msgs` (after image_recognition#303), `picovoice_msgs`,
`robocup_knowledge` (13 dependents), `telegram_ros`, `test_tools` (uses `tf_conversions`),
`text_to_speech`, `topological_action_planner_msgs`, `tue_msgs`.

**Layer 1:** `depthimage_to_navscan_rgbd`, `ed_navigation` (needs the Nav2 decision because it uses
`cb_base_navigation_msgs`), `ed_people_recognition`, `ed_python` (10 dependents),
`ed_sensor_integration`, `head_ref`, `hmi`, `people_recognition_2d`, `picovoice_driver` (uses
`ddynamic_reconfigure`, which has no ROS 2 version: switch to parameters), `tue_manipulation_msgs`.

**Layer 2:** `dragonfly_speech_recognition`, `ed_perception`, `ed_robocup`, **`hero_bridge`**
(also blocked on HSR ROS 2 targets: `hsrb_interface_py`, `tmc_msgs`), `people_recognition_3d`,
**`robot_skills`** (22 dependents; also needs smach and Nav2), `tue_mobile_ui`.

**Layer 3:** **`hero_bringup`**, `hero_skills`, `people_recognition`, `robot_smach_states`
(20 dependents).

**Layer 4+:** the 19 `challenge_*` packages, then `action_server`, `challenge_demo`,
`conversation_engine`, `nl_robot_console`, `challenge_gpsr`, `tue_robocup`.

Critical path to a running HERO: `test_tools` → `ed_python` → `robot_skills` → `robot_smach_states`
→ challenges. `robot_skills` waits on 15 unported packages plus the smach and Nav2 decisions.

### HSR (Toyota) targets still point at ROS 1

`hsr-setup` only installs the Toyota apt repo up to focal. On Jazzy these targets resolve to
non-existent `ros-jazzy-*` debs: `ros-hsrb_description`, `ros-hsrb_full`, `ros-hsrb_interface_py`,
`ros-hsrb_analytic_ik`, `ros-tmc_msgs`, `ros-tmc_control_msgs`, `ros-tmc_desktop_full`,
`ros-tmc_suction`. Only `ros-tmc_manipulation_msgs` already points at `hsr-project/tmc_common_msgs`.

Toyota's ROS 2 stack is **source-only** on GitHub (`hsr-project`, `jazzy` branches, last updated
2026-10). Its own docs clone about 21 repos. Each needs a `default:` git source (with a pinned
`version:`) and a `noetic:` system source. ROS 1 package names that moved or disappeared:

| ROS 1 | ROS 2 |
| --- | --- |
| `hsrb_description` (`hsrb_description` repo, `master`) | `hsrb_common/hsrb_description` |
| `hsrb_moveit_config` (own repo) | `hsrb_moveit/hsrb_moveit_config` |
| `hsrb_gazebo_bringup` (own repo, Gazebo Classic) | `hsrb_simulator/hsrb_gazebo_bringup` (gz sim) |
| `hsrb_interface_py` | `hsrb_interfaces/hsrb_interface_py` (new API) |
| `tmc_msgs` `Voice`/`TalkRequest` | `tmc_voice/tmc_voice_msgs` |
| `hsrb_impedance_control`, `hsrb_trajectory_filter`, `hsrb_joint_impedance_control`, `tmc_suction`, `tmc_force_torque_sensor_compensation`, `tmc_camera_respawner`, `tmc_journald`, `tmc_rectifier`, `tmc_openni(2)_launch`, `hsrb_common_config`, `laser_scan_matcher` | **none published.** Odometry uses `ros2_laser_scan_matcher`; depth rectification uses `tmc_depth_calibration`. |

Only one possibly closed piece: `tmc_talk_hoya_py` needs the HOYA TTS engine. Verify it on the robot.

## Part 2: hero_bringup

### What it is today

| Part | Purpose |
| --- | --- |
| `launch/start.launch` | Real robot: runs `hero_robot_service`. Sim: includes `hero_bringup.launch`. Always runs `check_toyota_software`. |
| `launch/hero_bringup.launch` | Everything TU/e: laser filter, head_ref, ros_to_rgbd, speech, Toyota manipulation (safe_pose_changer, trajectory_filter, timeopt, planner, impedance control), hero_bridge nodes, odometer. Sim branch includes `simulation.launch`. |
| Vendored Toyota ROS 1 launch: `hsrb_bringup/`, `hsrb_gazebo_bringup/`, `hsrb_description/`, `hsrb_moveit_config/`, `hsrb_impedance_control/`, `tmc_talk_hoya_py/` | Copies exist to (1) move the stack from `/hsrb` to `/hero`, (2) rename topics to TU/e names (`base/measurements`, `base/references`, `body/joint_trajectory_action`, `joint_states_hardware`), and (3) select sensors. |
| `launch/simulation/*` | Gazebo Classic `empty_world` plus about 90 remaps from `/hsrb/...` to `/hero/...`, object spawner, pose setter. |
| `launch/state_machines/*.launch` (24) | Thin wrappers: `robot_launch_files` includes plus one challenge/action_server node. |
| `scripts/` | `hero_robot_service` + `robot_service.py` (fork of Toyota's), `hero_roscore_service`, version check, systemd installers, `battery_conversion_node`, `gazebo_pose_setter`, `reset_base_roll_joint`. |
| `parameters/` | Read by `robot_launch_files` through `$ROBOT_BRINGUP_PATH`. |
| `env-hooks/99.hero_functions.bash` | `hero-<launch>` shell functions and systemd unit generation. |

`robot_launch_files` is **already on ROS 2** (#86, 2026-08-19). Its `docs/ros2_migration.md`
covers the generic half: the `ros__parameters` wrapping table for every file in `parameters/`, the
removed `machine` argument, renamed arguments, and the costmap nesting.

### How Toyota's ROS 2 stack differs from what hero_bringup assumes

1. **Root namespace, with hard-coded absolute names.** Examples: `('robot_description',
   '/robot_description')`, joint_state_publisher `source_list: ['/joint_states']`, and the gz bridge
   publishing `/scan`, `/imu/data` and `/head_rgbd_sensor/...`. Toyota's own TODO in `controllers.py`
   admits this makes multi-robot use awkward. A `PushRosNamespace('hero')` around their launch files
   does **not** work cleanly, because absolute names ignore it.
2. **The robot service launches fixed files.** `hsrb_robot_launch/robot_service.py` runs
   `ros2 launch hsrb_robot_launch boot_app.launch.py` (manipulation, Toyota navigation and teleop,
   gated by `USE_MANIPULATION`/`USE_NAVIGATION`/`USE_TELEOP`) and
   `ros2 launch hsrb_bringup robot.launch.py` (ros2_control, sensors, odometry, bumper, align,
   status LED). There is no roscore anymore.
3. **Sensor switches shrank.** `robot.launch.py` hard-codes the HSR-B arguments: head center camera
   on, stereo always launched (`hsr_base.py` has no stereo switch). HERO runs with head-center and
   stereo off.
4. **Manipulation moved into Toyota's `boot_app`.** `hsrb_common_launch/hsrb_manipulation.py` starts
   the planner, timeopt filter, safe_pose_changer, collision_environment and
   attached_object_publisher. Impedance control and the trajectory filter have no ROS 2 version.
5. **The simulator is gz sim (Harmonic).** `hsrb_gazebo_bringup/gazebo_bringup.launch.py` takes
   `world_file_name` and `robot_pos_x/y/z/robot_rpy_Y`, and spawns through `ros_gz_sim create`.
   Gazebo Classic, `gazebo_ros` and `SpawnModel` are gone.
6. **Odometry topic differs between sim and real in Toyota's own launch** (`odom_topic:=switched_odom`
   on the robot, `odom` in sim). Pin down which topic TU/e uses as `base/measurements` so sim and real
   match (a hard requirement).
7. **Battery:** `hsrb_power_ecu` has a `battery_state_publisher`, so `battery_conversion_node` is
   probably obsolete.
8. **RGBD:** the Xtion runs in a `ComposableNodeContainer` named `container` in namespace
   `head_rgbd_sensor`, and `rgbd` already registers `rgbd::RosToRGBDComponent`. So the ROS 1
   nodelet-in-the-camera-manager trick maps to `LoadComposableNodes` into
   `/head_rgbd_sensor/container`.

### Decision 1: namespaces (recommendation: Toyota at root, TU/e stays under `/hero`)

| Option | Cost |
| --- | --- |
| **A. Toyota unmodified at root; TU/e nodes under `/hero`; Toyota-facing names configured in `hero_skills/hero.py`** (`/joint_states`, `/wrist_wrench/raw`, `/arm_trajectory_controller/follow_joint_trajectory`, odom/cmd_vel topics, `/runstop_button`, `/head_rgbd_sensor/...`) | No Toyota launch file is copied. All vendored dirs, the 90-line remap wall and the version check go away. Toyota updates become a target `version:` bump. The cost is one config change in `hero.py`, which the robot_skills port has to touch anyway. |
| B. Push `/hero` onto Toyota's stack | Requires forking Toyota's launch files again to fix the absolute names. That repeats the ROS 1 situation, including the version-compatibility bookkeeping. |
| C. Drop `/hero` everywhere | `robot_skills`, `robot_launch_files` parameters and ED configs build names from `robot_name` throughout, so the change is large. On ROS 2, one robot per `ROS_DOMAIN_ID` makes the namespace less necessary, but that is a bigger change than A. |

A fits the "limit custom code" rule: hero_bringup becomes composition only.

### Decision 2: robot service (recommendation: thin subclass)

Toyota's `HsrbRobotService` can't pass HERO's sensor set (point 3). The options:
- **Subclass** `hsrb_robot_launch.robot_service.HsrbRobotService` and override only `launch_nodes`,
  to run `hero_bringup hero_robot.launch.py`. That file includes Toyota's `hsr_base.py` with
  `use_head_center_camera:=False` plus `boot_app.launch.py` with `USE_NAVIGATION=false`. It is about
  20 lines, replacing the 400-line ROS 1 fork.
- Upstream a `use_head_stereo_camera` argument to `hsrb_robot/hsrb_bringup/hsr_base.py`. Until it
  lands, the stereo camera keeps running (or copy that one file).
- Stop restarting the TU/e stack on every run-stop cycle: `hero_bringup.launch.py` becomes its own
  systemd unit. DDS reconnects by itself; ROS 1 needed the restart because of the master.

### File-by-file plan

| ROS 1 | ROS 2 |
| --- | --- |
| `start.launch` | `start.launch.py`: sim includes `hero_bringup.launch.py` + `simulation.launch.py`; real starts nothing (systemd runs the robot service and `hero_bringup.launch.py`). |
| `hero_bringup.launch`, rosparam of `hero_description/custom/*.yaml` | Drop. No global parameter server; `robot_skills` must read these YAMLs from `hero_description`'s share dir. |
| `hero_bringup.launch`, laser filter | `laser_filters` (apt) `scan_to_scan_filter_chain`, `/scan` → `/hero/base_laser/scan`, **same in sim and real** (ROS 1 remapped the sim laser directly). Filter YAML to ROS 2 format. |
| head.launch, picovoice, speech_recognition, text_to_speech, mobile_ui_server | Include the `robot_launch_files` `*.launch.py` under `PushRosNamespace('hero')`. Drop the `machine` argument; remap `neck/measurements` → `/joint_states`. |
| ros_to_rgbd nodelet (real) / node (sim) | `LoadComposableNodes` of `rgbd::RosToRGBDComponent` into `/head_rgbd_sensor/container` on the robot. In sim, use an own container so both paths are composable. `get_3d_point_from_image_roi_node` is unchanged. |
| Manipulation group | Drop. Toyota's `boot_app` (real) and `use_manipulation` (sim) start it. **Gap:** impedance control and the trajectory filter have no ROS 2 version; check whether `manipulation_bridge.launch` is the only user. |
| hero_bridge nodes | Unchanged list, after the hero_bridge port (`tmc_voice_msgs`, new `hsrb_interface_py`, drop the `ed_tmc_collision_msgs` use). |
| odometer | After the `test_tools` port. |
| `simulation/gazebo.launch`, `simulation.launch`, `hsrb_gazebo_bringup/*` | One `simulation.launch.py` including Toyota `gazebo_bringup.launch.py` with `world_file_name:=$ROBOT_ENV/model.sdf` and `robot_pos_*` from `ROBOT_INIT_*`. Needs: the ed_object_models worlds load in gz sim (`GZ_SIM_RESOURCE_PATH`, `model://` URIs), and `spawn_sdf_in_gazebo.py` / `gazebo_pose_setter` ported to gz services. |
| `tools/rqt.launch`, `rviz.launch`, `webserver.launch` | Includes of the `robot_launch_files` equivalents. |
| `state_machines/*.launch` (24) | Ideally one parametrised `state_machine.launch.py challenge:=...` plus a small table, rather than 24 copies. `required="true"` → `OnProcessExit` + `Shutdown`. |
| `hsrb_bringup/`, `hsrb_description/`, `hsrb_moveit_config/`, `hsrb_impedance_control/`, `tmc_talk_hoya_py/`, `hsrb_bringup/params/analyzers` | Delete. Diagnostics come from Toyota's `diagnostics.launch.py`. |
| `machines/*.machine` | Delete. hero2 processes are already systemd units. |
| `hero_robot_service`, `robot_service.py`, `hero_roscore_service`, `hsrb_logger.launch`, `*-roscore.service` | Replaced by the decision-2 subclass. No roscore. |
| `check_toyota_software`, `update_toyota_software_version`, `toyota_*_versions.yaml` | Delete. The `version:` pins in tue-env targets replace the runtime check. |
| `battery_conversion_node` | Probably delete (`hsrb_power_ecu` publishes `BatteryState`). Verify on the robot. |
| `parameters/*` | Wrap per the `robot_launch_files` table. Costmap/global-planner files go with the Nav2 work. Drop `essentials/robot_state_publisher.yaml` for HERO (Toyota runs RSP). |
| systemd units, `install_systemd_*` | `roslaunch` → `ros2 launch`, `rosrun` → `ros2 run`, roscore units removed. |
| `env-hooks/99.hero_functions.bash` | `catkin_add_env_hooks` → `ament_environment_hooks`; `rospack find` → `ros2 pkg prefix --share`; `*.launch` → `*.launch.py`. |
| `CMakeLists.txt`/`package.xml` | `ament_cmake` + `ament_cmake_python`, install launch/parameters/scripts, **complete `exec_depend` list**. |

### Other open items

- **Middleware between hero1, hero2 and the laptops.** Default DDS multicast over Wi-Fi is fragile.
  Options are a discovery server or `rmw_zenoh`; this replaces `ROS_MASTER_URI`.
- **Nav2 input:** `hsrb_rosnav/hsrb_rosnav_config/config/nav2_params.yaml` is Toyota's HSR Nav2 config
  (DWB). It is a useful reference for the Nav2 spec, which picked MPPI in §4.6.
