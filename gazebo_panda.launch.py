import os
import xml.etree.ElementTree as ET

from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # ==========================================
    # PROJECT PATHS
    # ==========================================

    project_dir = Path(__file__).resolve().parent

    world_file = project_dir / "worlds" / "pick_place.sdf"

    controller_config = (
        project_dir / "config" / "ros2_controllers.yaml"
    )

    if not controller_config.is_file():
        raise FileNotFoundError(
            f"Controller configuration not found: {controller_config}"
        )

    panda_package = Path(
        get_package_share_directory(
            "moveit_resources_panda_moveit_config"
        )
    )

    # ==========================================
    # LOAD MOVEIT CONFIGURATION
    # ==========================================

    moveit_config = (
        MoveItConfigsBuilder(
            "moveit_resources_panda"
        )
        .robot_description(
            file_path="config/panda.urdf.xacro",
            mappings={
                "ros2_control_hardware_type": "mock_components"
            }
        )
        .robot_description_semantic(
            file_path="config/panda.srdf"
        )
        .planning_pipelines(
            pipelines=["ompl"]
        )
        .to_moveit_configs()
    )

    # ==========================================
    # MODIFY ROBOT DESCRIPTION FOR GAZEBO
    # ==========================================

    urdf = moveit_config.robot_description[
        "robot_description"
    ]

    root = ET.fromstring(urdf)

    # Replace mock hardware with Gazebo hardware
    for plugin in root.findall(".//ros2_control/hardware/plugin"):

        if plugin.text.strip() == "mock_components/GenericSystem":

            plugin.text = "gz_ros2_control/GazeboSimSystem"

    # ==========================================
    # FIX THE ROBOT TO THE TABLE
    # ==========================================

    ET.SubElement(
        root,
        "link",
        {"name": "world"}
    )

    fixed_joint = ET.SubElement(
        root,
        "joint",
        {
            "name": "world_to_panda",
            "type": "fixed"
        }
    )

    ET.SubElement(
        fixed_joint,
        "parent",
        {"link": "world"}
    )

    ET.SubElement(
        fixed_joint,
        "child",
        {"link": "panda_link0"}
    )

    # Table surface is at z = 0.75 m
    ET.SubElement(
        fixed_joint,
        "origin",
        {
            "xyz": "0 0 0.75",
            "rpy": "0 0 0"
        }
    )

    # ==========================================
    # ADD GAZEBO ROS2 CONTROL PLUGIN
    # ==========================================

    gazebo = ET.SubElement(root, "gazebo")

    plugin = ET.SubElement(
        gazebo,
        "plugin",
        {
            "filename": "libgz_ros2_control-system.so",
            "name": "gz_ros2_control::GazeboSimROS2ControlPlugin"
        }
    )

    # Load our local controller configuration
    ET.SubElement(
        plugin,
        "parameters"
    ).text = str(controller_config)

    modified_urdf = ET.tostring(
        root,
        encoding="unicode"
    )

    # ==========================================
    # MODIFY SEMANTIC DESCRIPTION
    # ==========================================

    srdf = moveit_config.robot_description_semantic[
        "robot_description_semantic"
    ]

    srdf_root = ET.fromstring(srdf)

    # Remove virtual joint because the URDF
    # now contains a fixed world joint
    for virtual_joint in srdf_root.findall("virtual_joint"):

        srdf_root.remove(virtual_joint)

    modified_srdf = ET.tostring(
        srdf_root,
        encoding="unicode"
    )

    # ==========================================
    # GAZEBO RESOURCE PATH
    # ==========================================

    existing_resource_path = os.environ.get(
        "GZ_SIM_RESOURCE_PATH",
        ""
    )

    resource_paths = [
        str(panda_package.parent),
        str(project_dir)
    ]

    if existing_resource_path:
        resource_paths.append(existing_resource_path)

    resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join(resource_paths)
    )

    # ==========================================
    # START GAZEBO
    # ==========================================

    gazebo_sim = ExecuteProcess(
        cmd=[
            "gz",
            "sim",
            "-r",
            str(world_file)
        ],
        output="screen"
    )

    # ==========================================
    # ROBOT STATE PUBLISHER
    # ==========================================

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(
                    modified_urdf,
                    value_type=str
                ),
                "use_sim_time": True
            }
        ]
    )

    # ==========================================
    # SIMULATION CLOCK BRIDGE
    # ==========================================

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen"
    )

    # ==========================================
    # SPAWN PANDA
    # ==========================================

    spawn_panda = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "pick_place",
            "-topic", "/robot_description",
            "-name", "panda"
        ],
        output="screen"
    )

    # ==========================================
    # JOINT STATE BROADCASTER
    # ==========================================

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120"
        ],
        output="screen"
    )

    # ==========================================
    # PANDA ARM CONTROLLER
    # ==========================================

    panda_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "panda_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",

            # Explicitly load controller parameters
            "--param-file",
            str(controller_config)
        ],
        output="screen"
    )

    # ==========================================
    # PANDA HAND CONTROLLER
    # ==========================================

    panda_hand_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "panda_hand_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",

            # Explicitly load controller parameters
            "--param-file",
            str(controller_config)
        ],
        output="screen"
    )

    # ==========================================
    # MOVEIT MOVE_GROUP
    # ==========================================

    moveit_parameters = moveit_config.to_dict()

    moveit_parameters["robot_description"] = ParameterValue(
        modified_urdf,
        value_type=str
    )

    moveit_parameters["robot_description_semantic"] = ParameterValue(
        modified_srdf,
        value_type=str
    )

    moveit_parameters["use_sim_time"] = True

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[moveit_parameters]
    )

    # ==========================================
    # LAUNCH EVERYTHING
    # ==========================================

    return LaunchDescription([
        resource_path,
        gazebo_sim,
        robot_state_publisher,
        clock_bridge,
        spawn_panda,
        joint_state_broadcaster,
        panda_arm_controller,
        panda_hand_controller,
        move_group
    ])