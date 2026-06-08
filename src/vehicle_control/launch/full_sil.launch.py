# WIP / stub - SIL only, not hardware-verified
"""full_sil.launch: hd_path -> pure_pursuit -> sil_vehicle_sim -> can_uplink.

Extends sil_loop.launch by also bringing up can_uplink_node, so the whole
software loop runs AND its off-vehicle telemetry (0x10D Ego_Pose / 0x104
Route_Status / 0x102 Realtime_KPI) is put on a CAN bus. Everything is software
only -- /ego_pose is the kinematic sim stand-in, not real localization.

Local frame (keeps ego and 0x10D Ego_X/Y inside the DBC +-327 m range):
  Pick a route (route_link_ids) and move the HD map so the route's first vertex
  is the local origin:  map_offset_xy = -(route_start in HD coords).  The sim
  then starts at ~(0,0), so ego stays near the origin for a short route.
  pure_pursuit_node needs no offset param -- it consumes /reference_path and
  /ego_pose, which are already in this shifted (pose) frame.

  Defaults below are for centerline id 83485 (len 15.4 m), computed offline from
  ~/maps/testarea_all_enu.json (chain_by_ids + resample). Override for a
  different route -- do not hand-edit these to fabricated values.

CAN: can_uplink sends on `can_interface`/`can_channel`. Default is python-can
`virtual`, which is IN-PROCESS only (an external sniffer in another process will
NOT see it). The authoritative, capturable, headless check is the in-process
integration test (vehicle_control/test/test_full_sil_loop.py). For live
multi-process capture, set can_interface:=socketcan can_channel:=vcan0 after
`sudo modprobe vcan && sudo ip link add vcan0 type vcan && sudo ip link set vcan0 up`.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _floats(csv):
    return [float(v) for v in csv.split(",") if v.strip() != ""]


def _ints(csv):
    return [int(v) for v in csv.split(",") if v.strip() != ""]


def _setup(context, *args, **kwargs):
    map_path = LaunchConfiguration("map_path").perform(context)
    route_ids = _ints(LaunchConfiguration("route_link_ids").perform(context))
    map_offset = _floats(LaunchConfiguration("map_offset_xy").perform(context))
    init_pose = _floats(LaunchConfiguration("initial_pose").perform(context))
    wheelbase = float(LaunchConfiguration("wheelbase").perform(context))
    can_interface = LaunchConfiguration("can_interface").perform(context)
    can_channel = LaunchConfiguration("can_channel").perform(context)
    can_bitrate = int(LaunchConfiguration("can_bitrate").perform(context))

    if len(init_pose) < 3:
        init_pose = (init_pose + [0.0, 0.0, 0.0])[:3]
    if len(map_offset) < 2:
        map_offset = [0.0, 0.0]

    hd_params = {"map_path": map_path, "map_offset_xy": map_offset}
    if route_ids:
        # route_link_ids is INTEGER_ARRAY since the dynamic_typing fix on
        # hd_path_node; passing ids here no longer crashes the node.
        hd_params["route_link_ids"] = route_ids

    return [
        Node(
            package="hd_planning", executable="hd_path_node", name="hd_path_node",
            output="screen", parameters=[hd_params],
        ),
        Node(
            package="vehicle_control", executable="pure_pursuit_node",
            name="pure_pursuit_node", output="screen",
            parameters=[{"wheelbase_m": wheelbase}],
        ),
        Node(
            package="vehicle_control", executable="sil_vehicle_sim",
            name="sil_vehicle_sim", output="screen",
            parameters=[{"wheelbase_m": wheelbase, "initial_pose_xy_yaw": init_pose}],
        ),
        Node(
            package="valeo_can_bridge", executable="can_uplink_node",
            name="can_uplink_node", output="screen",
            parameters=[{
                "can_interface": can_interface,
                "can_channel": can_channel,
                "can_bitrate": can_bitrate,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "map_path",
            default_value=os.path.expanduser("~/maps/testarea_all_enu.json")),
        DeclareLaunchArgument("route_link_ids", default_value="83485"),
        # = -(route 83485 start vertex in HD coords); brings the route to the
        # local origin. Recompute offline if route_link_ids changes.
        DeclareLaunchArgument("map_offset_xy", default_value="-1719.6452,-156.3222"),
        DeclareLaunchArgument("initial_pose", default_value="0.0,0.0,0.2111"),
        DeclareLaunchArgument("wheelbase", default_value="0.5"),  # UNMEASURED (확인 필요)
        DeclareLaunchArgument("can_interface", default_value="virtual"),
        DeclareLaunchArgument("can_channel", default_value="sil_full_can"),
        DeclareLaunchArgument("can_bitrate", default_value="500000"),
        OpaqueFunction(function=_setup),
    ])
