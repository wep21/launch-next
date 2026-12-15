"""Optional ROS test client for the isolated demos. Never starts a launcher or sends motion goals."""

import argparse
import struct
import time

import rclpy
from rclpy.action import ActionClient


def wait(node, future, timeout=15.0):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError("No ROS response")
    return future.result()


def panda(node):
    from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
    from moveit_msgs.srv import GetMotionPlan

    client = node.create_client(GetMotionPlan, "/plan_kinematic_path")
    if not client.wait_for_service(timeout_sec=45.0):
        raise TimeoutError("MoveIt planning service not found")
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = "panda_arm"
    plan.pipeline_id = "ompl"
    plan.allowed_planning_time = 4.0
    plan.num_planning_attempts = 1
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    joints = plan.start_state.joint_state
    joints.name = [f"panda_joint{i}" for i in range(1, 8)] + [
        "panda_finger_joint1",
        "panda_finger_joint2",
    ]
    joints.position = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.02, 0.02]
    joints.header.stamp = node.get_clock().now().to_msg()
    goal = Constraints()
    for name, position in zip(joints.name[:7], joints.position[:7], strict=True):
        goal.joint_constraints.append(
            JointConstraint(
                joint_name=name,
                position=position + (0.15 if name == "panda_joint1" else 0.0),
                tolerance_above=0.001,
                tolerance_below=0.001,
                weight=1.0,
            )
        )
    plan.goal_constraints = [goal]
    result = wait(node, client.call_async(request)).motion_plan_response
    points = result.trajectory.joint_trajectory.points
    if result.error_code.val != MoveItErrorCodes.SUCCESS or not points:
        raise RuntimeError(f"MoveIt planning failed with {result.error_code.val}")
    print(f"MoveIt returned {len(points)} trajectory points")


def nav2(node):
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import ComputePathToPose

    servers = [
        "following_server",
        "map_server",
        "controller_server",
        "smoother_server",
        "planner_server",
        "route_server",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "bt_navigator",
        "waypoint_follower",
        "docking_server",
    ]
    deadline = time.monotonic() + 90.0
    for name in servers:
        client = node.create_client(GetState, f"/{name}/get_state")
        if not client.wait_for_service(
            timeout_sec=max(0.0, deadline - time.monotonic())
        ):
            raise TimeoutError(f"Could not discover {name}")
        while time.monotonic() < deadline:
            state = wait(
                node, client.call_async(GetState.Request()), 25.0
            ).current_state
            if state.id == State.PRIMARY_STATE_ACTIVE:
                break
            time.sleep(0.4)
        else:
            raise TimeoutError(f"{name} did not activate")
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=5.0):
        raise TimeoutError("Path planner not available")
    request = ComputePathToPose.Goal()
    request.planner_id = "GridBased"
    request.use_start = True
    for pose, x in [(request.start, -0.5), (request.goal, 1.5)]:
        pose.header.frame_id = "map"
        pose.pose.orientation.w = 1.0
        pose.pose.position.x = x
        pose.pose.position.y = 0.5
    handle = wait(node, client.send_goal_async(request))
    if not handle.accepted:
        raise RuntimeError("Path planner rejected the request")
    result = wait(node, handle.get_result_async()).result
    if (
        result.error_code
        or len(result.path.poses) < 2
        or result.path.header.frame_id != "map"
    ):
        raise RuntimeError(
            f"Nav2 planning failed with {result.error_code} {result.error_msg}"
        )
    print(f"{len(servers)} active servers, {len(result.path.poses)} poses in map")


def autoware(node):
    from autoware_planning_msgs.msg import RouteState
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField

    odom_pub = node.create_publisher(Odometry, "/localization/kinematic_state", 1)
    lidar = "/sensing/lidar/top"
    cloud_pub = node.create_publisher(
        PointCloud2, f"{lidar}/pointcloud_raw_ex", qos_profile_sensor_data
    )
    states, widths = set(), set()
    node.create_subscription(
        RouteState,
        "/mission_planner/state",
        lambda msg: states.add(msg.state),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        PointCloud2,
        f"{lidar}/voxel_grid_downsample_filter/pointcloud",
        lambda msg: widths.add(msg.width),
        qos_profile_sensor_data,
    )
    odom = Odometry()
    odom.header.frame_id = "map"
    odom.child_frame_id = "base_link"
    odom.pose.pose.orientation.w = 1.0
    cloud = PointCloud2(height=1, width=3, point_step=16, row_step=48, is_dense=True)
    cloud.header.frame_id = "base_link"
    fields = [
        ("x", 0, PointField.FLOAT32),
        ("y", 4, PointField.FLOAT32),
        ("z", 8, PointField.FLOAT32),
        ("intensity", 12, PointField.UINT8),
        ("return_type", 13, PointField.UINT8),
        ("channel", 14, PointField.UINT16),
    ]
    cloud.fields = [
        PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in fields
    ]
    cloud.data = b"".join(
        struct.pack("<fffBBH", x, 0.1, 0.1, 1, 0, 0) for x in [0.1, 0.2, 3.2]
    )
    deadline = time.monotonic() + 45.0
    while time.monotonic() < deadline:
        cloud.header.stamp = odom.header.stamp = node.get_clock().now().to_msg()
        odom_pub.publish(odom)
        cloud_pub.publish(cloud)
        rclpy.spin_once(node, timeout_sec=0.1)
        if RouteState.UNSET in states and 2 in widths:
            print("Mission Planner reached UNSET, filtered 3 points to 2")
            return
        time.sleep(0.12)
    raise TimeoutError(f"Unexpected route states {states} or voxel counts {widths}")


def main():
    probes = {"nav2": nav2, "panda": panda, "autoware": autoware}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("demo", choices=probes)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("launch_next_probe")
    try:
        probes[args.demo](node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
