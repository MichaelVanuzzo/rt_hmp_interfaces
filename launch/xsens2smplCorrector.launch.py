import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():

    ld = LaunchDescription()

    declare_use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (bag) clock if true",
    )
    ld.add_action(declare_use_sim_time_arg)
    use_sim_time = LaunchConfiguration("use_sim_time")

    xsens_package_directory = get_package_share_directory("rt_hmp_interfaces")
    mvn2smpl_mapping_file_path = os.path.join(xsens_package_directory, "config", "mvn2smpl_mapping.yaml")

    xsens2smplCorrector = Node(
        package="rt_hmp_interfaces",
        executable="xsens2smplCorrector",
        name="xsens2smplCorrector",
        namespace="pose_estimation",
        output="screen",
        parameters=[
            {"input_mvn_skeleton_topic": "xsens/mvn/suit0/skeleton"},
            {"mvn2smpl_mapping_file_path": mvn2smpl_mapping_file_path},
            {"listening_duration_seconds": 2.0},
            {"correction_service_name": "start_computing_correction"},
            {"correction_links_markers_topic": "correction_links_markers"},
            {"correction_factor_topic": "correction_factor"},
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    ld.add_action(xsens2smplCorrector)

    return ld
