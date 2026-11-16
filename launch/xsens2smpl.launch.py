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

    declare_timing_log_dir_arg = DeclareLaunchArgument(
        "timing_log_dir",
        default_value="",
        description="Optional directory for timing CSV logs (disabled if empty)",
    )
    ld.add_action(declare_timing_log_dir_arg)
    timing_log_dir = LaunchConfiguration("timing_log_dir")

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
            {"timing_log_dir": timing_log_dir},
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    ld.add_action(xsens2smpl)

    return ld
