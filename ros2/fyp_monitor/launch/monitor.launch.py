import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

CALIBRATION = "/root/colcon_ws/src/fyp_teleop/ros2/fyp_arm/config/arm_calibration.yaml"
# Read from the repo, so edits to the safety limits apply on restart without a rebuild.
SAFETY = "/root/colcon_ws/src/fyp_teleop/ros2/fyp_arm/config/safety.yaml"

# Only meshes and images under package:// may be fetched through the bridge.
MESH_ALLOWLIST = [r"^package://(?:[-\w%]+/)*[-\w%.]+\.(?:stl|STL|dae|obj|glb|gltf|png|jpg|jpeg)$"]


def generate_launch_description():
    # Same model as Yahboom's dofbot.urdf, with lighter meshes that load quickly in the dashboard.
    urdf_path = os.path.join(get_package_share_directory("fyp_monitor"), "urdf", "dofbot_light.urdf")
    with open(urdf_path) as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        # Publishes the real arm's measured joint angles and serves the Arm Console on port 8081.
        # The calibration file lives in the source tree so the console's edits survive rebuilds.
        Node(package="fyp_arm", executable="arm_driver", output="screen",
             parameters=[{"calibration_file": CALIBRATION, "safety_file": SAFETY}]),
        # Teleop: task space (the gripper follows the operator's wrist) or joint mode. Starts in mode
        # off, switched from the Arm Console. Live teleop stays refused while allow_live is false.
        Node(package="fyp_arm", executable="teleop", output="screen",
             parameters=[{"calibration_file": CALIBRATION}]),
        # Body model: arm and remote directions relative to the torso, after a two-pose calibration.
        Node(package="fyp_arm", executable="body", output="screen"),
        # Puts the IMU boards' frames (published by fyp_imu_bridge) 30 cm beside the arm.
        Node(package="tf2_ros", executable="static_transform_publisher", output="screen",
             arguments=["--frame-id", "base_link", "--child-frame-id", "imu_display",
                        "--y", "0.3", "--z", "0.1"]),
        Node(package="foxglove_bridge", executable="foxglove_bridge", output="screen",
             parameters=[{"port": 8765, "address": "::", "asset_uri_allowlist": MESH_ALLOWLIST}]),
    ])
