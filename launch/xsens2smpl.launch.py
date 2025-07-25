import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    ld = LaunchDescription()

    xsens_package_directory = get_package_share_directory("rt_hmp_interfaces")
    mvn2smpl_mapping_file_path = os.path.join(xsens_package_directory, "config", "mvn2smpl_mapping.yaml")

    xsens2smpl = Node(
        package="rt_hmp_interfaces",
        executable="xsens2smpl",
        name="xsens2smpl",
        namespace="pose_estimation",
        output="screen",
        parameters=[
            {"input_mvn_skeleton_topic": "xsens/mvn/suit0/skeleton"},
            {"output_human_pose_topic": "xsens2smpl/human_pose"},
            {"output_smpl_skeleton_topic": "xsens2smpl/skeleton"},
            {"skeleton_id": -1},
            {"publish_smpl_skeleton_tfs": True},
            {"mvn2smpl_mapping_file_path": mvn2smpl_mapping_file_path},
            {"correction_factor_topic": "correction_factor"},
        ],
    )

    ld.add_action(xsens2smpl)

    return ld
