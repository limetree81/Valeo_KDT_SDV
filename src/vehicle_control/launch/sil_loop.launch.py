# WIP / stub - SIL only, not hardware-verified, pending review
"""SIL loop launch: hd_path_node -> pure_pursuit_node -> obstacle_reaction_node -> sil_vehicle_sim.

Brings up the planner, the controller, and the kinematic vehicle stand-in so the
plan+control chain runs over the real HD map entirely in software. The sim
publishes /ego_pose, which closes the loop back into the planner and controller.

Args (all overridable, e.g. `route_link_ids:=54874,84921`):
  map_path          HD map json (default ~/ros2_ws/maps/testarea_all_enu.json)
  route_link_ids    csv of int centerline ids; empty -> hd_path fallback chaining
  initial_pose      "x,y,yaw" ENU metres for the sim start (near route start)
  goal              "x,y" ENU metres; published once on /goal_pose (optional when
                    route_link_ids is set -- planner then runs to the route end)
  wheelbase         m, shared by controller + sim (UNMEASURED placeholder, 확인 필요)

NOTE: this is a software-only verification loop. /ego_pose here is a perfect
kinematic stand-in, not real localization. hd_path_node's map_offset_xy default
is now the fixed system datum (common.yaml 정본) -- initial_pose/goal are in the
datum frame, not raw HD/json coords.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _floats(csv):
    return [float(v) for v in csv.split(",") if v.strip() != ""]


def _ints(csv):
    return [int(v) for v in csv.split(",") if v.strip() != ""]


def _setup(context, *args, **kwargs):
    map_path = LaunchConfiguration("map_path").perform(context)
    route_ids = _ints(LaunchConfiguration("route_link_ids").perform(context))
    init_pose = _floats(LaunchConfiguration("initial_pose").perform(context))
    goal_csv = LaunchConfiguration("goal").perform(context).strip()
    wheelbase = float(LaunchConfiguration("wheelbase").perform(context))

    if len(init_pose) < 3:
        init_pose = (init_pose + [0.0, 0.0, 0.0])[:3]

    # Only override route_link_ids when non-empty. NOTE: hd_path_node declares
    # route_link_ids with an empty-list default, which rclpy (humble) infers as
    # BYTE_ARRAY -- passing an INTEGER_ARRAY override there currently crashes that
    # node (param type mismatch). That is an hd_path_node bug (owner: 금경훈,
    # feature/hd-path), not fixed here per "기존 코드 수정 금지". Until it is fixed,
    # drive the loop via fallback chaining: give an empty route_link_ids and a
    # `goal` near a centerline; hd_path_node then chains ego->goal best-effort.
    hd_params = {"map_path": map_path}
    if route_ids:
        hd_params["route_link_ids"] = route_ids

    nodes = [
        Node(
            package="hd_planning", executable="hd_path_node", name="hd_path_node",
            output="screen",
            parameters=[hd_params],
        ),
        Node(
            package="vehicle_control", executable="pure_pursuit_node",
            name="pure_pursuit_node", output="screen",
            parameters=[{"wheelbase_m": wheelbase}],
        ),
        # safety gate: /path_tracker/cmd_raw -> /path_tracker/cmd (장애물이면 speed=0+Stop).
        # pure_pursuit가 cmd_raw로 내보내므로 이 노드 없이는 sim이 명령을 못 받는다.
        Node(
            package="valeo_can_bridge", executable="obstacle_reaction_node",
            name="obstacle_reaction_node", output="screen",
        ),
        Node(
            package="vehicle_control", executable="sil_vehicle_sim",
            name="sil_vehicle_sim", output="screen",
            parameters=[{"wheelbase_m": wheelbase, "initial_pose_xy_yaw": init_pose}],
        ),
    ]

    # one-shot goal publish (only position is used by the planner; yaw ignored)
    if goal_csv:
        gx, gy = _floats(goal_csv)[:2]
        goal_pub = TimerAction(period=2.0, actions=[ExecuteProcess(  # delay so subs are up
            cmd=[
                "ros2", "topic", "pub", "-1", "/goal_pose",
                "geometry_msgs/msg/PoseStamped",
                "{header: {frame_id: map}, pose: {position: {x: %f, y: %f}, "
                "orientation: {w: 1.0}}}" % (gx, gy),
            ],
            output="screen",
        )])
        nodes.append(goal_pub)

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_path",
                              default_value=os.path.expanduser("~/ros2_ws/maps/testarea_all_enu.json")),
        DeclareLaunchArgument("route_link_ids", default_value=""),
        DeclareLaunchArgument("initial_pose", default_value="0.0,0.0,0.0"),
        DeclareLaunchArgument("goal", default_value=""),
        DeclareLaunchArgument("wheelbase", default_value="0.583"),
        OpaqueFunction(function=_setup),
    ])
