import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode


# ✅ Reusable bool resolver — same pattern as camera driver launch
def resolve_bool_param(context, name: str, default: str = "false") -> bool:
    """
    Safely resolves a LaunchConfiguration to a Python bool.
    Always use this when passing booleans into Node/ComposableNode parameters.
    Never pass LaunchConfiguration() directly into a parameter dict.
    """
    try:
        val = LaunchConfiguration(name, default=default).perform(context).strip().lower()
    except Exception:
        val = default.strip().lower()

    if val in ("true", "1", "yes"):
        return True
    elif val in ("false", "0", "no"):
        return False
    else:
        raise ValueError(
            f"[urdf_launch] Parameter '{name}' has unrecognized boolean value: '{val}'. "
            f"Expected 'true' or 'false'."
        )


def launch_setup(context, *args, **kwargs):
    bringup_dir = get_package_share_directory("depthai_descriptions_v3")
    use_base_descr = LaunchConfiguration("use_base_descr", default="false")
    xacro_path = ""
    if use_base_descr.perform(context) == "true":
        xacro_path = os.path.join(bringup_dir, "urdf", "base_descr.urdf.xacro")
    else:
        xacro_path = os.path.join(bringup_dir, "urdf", "depthai_descr.urdf.xacro")

    camera_model = LaunchConfiguration("camera_model", default="OAK-D")
    tf_prefix = LaunchConfiguration("tf_prefix", default="oak")
    base_frame = LaunchConfiguration("base_frame", default="oak")
    parent_frame = LaunchConfiguration("parent_frame", default="oak_parent_frame")
    cam_pos_x = LaunchConfiguration("cam_pos_x", default="0.0")
    cam_pos_y = LaunchConfiguration("cam_pos_y", default="0.0")
    cam_pos_z = LaunchConfiguration("cam_pos_z", default="0.0")
    cam_roll = LaunchConfiguration("cam_roll", default="1.5708")
    cam_pitch = LaunchConfiguration("cam_pitch", default="0.0")
    cam_yaw = LaunchConfiguration("cam_yaw", default="1.5708")
    namespace = LaunchConfiguration("namespace", default="")
    rs_compat = LaunchConfiguration("rs_compat", default="false")
    use_composition = LaunchConfiguration("use_composition", default="false")

    name = LaunchConfiguration("tf_prefix").perform(context)

    # ✅ Resolve use_sim_time as actual Python bool ONCE
    # Default is "false" so this file is safe to use standalone too
    use_sim_time = resolve_bool_param(context, "use_sim_time", default="false")

    robot_description = {
        "robot_description": Command(
            [
                "xacro",
                " ",
                xacro_path,
                " ",
                "camera_name:=",
                tf_prefix,
                " ",
                "camera_model:=",
                camera_model,
                " ",
                "base_frame:=",
                base_frame,
                " ",
                "parent_frame:=",
                parent_frame,
                " ",
                "cam_pos_x:=",
                cam_pos_x,
                " ",
                "cam_pos_y:=",
                cam_pos_y,
                " ",
                "cam_pos_z:=",
                cam_pos_z,
                " ",
                "cam_roll:=",
                cam_roll,
                " ",
                "cam_pitch:=",
                cam_pitch,
                " ",
                "cam_yaw:=",
                cam_yaw,
                " ",
                "rs_compat:=",
                rs_compat,
            ]
        ),
        # ✅ use_sim_time as bool alongside robot_description
        "use_sim_time": use_sim_time,
    }

    return [
        Node(
            package="robot_state_publisher",
            condition=UnlessCondition(use_composition),
            executable="robot_state_publisher",
            name=name + "_state_publisher",
            namespace=namespace,
            # ✅ robot_description dict already contains use_sim_time
            parameters=[robot_description],
        ),
        LoadComposableNodes(
            target_container=f"{namespace.perform(context)}/{name}_container",
            condition=IfCondition(use_composition),
            composable_node_descriptions=[
                ComposableNode(
                    package="robot_state_publisher",
                    plugin="robot_state_publisher::RobotStatePublisher",
                    name=name + "_state_publisher",
                    namespace=namespace,
                    # ✅ Same dict, use_sim_time is a real bool — crash is fixed
                    parameters=[robot_description],
                )
            ],
        ),
    ]


def generate_launch_description():
    declared_arguments = [
        # ✅ ADDED: declare use_sim_time so it resolves cleanly from parent
        #    without this, it leaks in as a raw untyped string from the parent
        #    launch context and cannot be safely resolved
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock. Must be passed as string 'true'/'false' across launch boundaries.",
        ),
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description='Specifies the namespace of the robot state publisher node. Default value will be ""',
        ),
        DeclareLaunchArgument(
            "camera_model",
            default_value="OAK-D",
            description="The model of the camera. Using a wrong camera model can disable camera features. Valid models: `OAK-D, OAK-D-LITE`.",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="oak",
            description="The name of the camera. It can be different from the camera model and it will be used as node `namespace`.",
        ),
        DeclareLaunchArgument(
            "base_frame",
            default_value="oak",
            description="Name of the base link.",
        ),
        DeclareLaunchArgument(
            "parent_frame",
            default_value="oak_parent_frame",
            description="Name of the parent link from other a robot TF for example that can be connected to the base of the OAK.",
        ),
        DeclareLaunchArgument(
            "cam_pos_x",
            default_value="0.0",
            description="Position X of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_pos_y",
            default_value="0.0",
            description="Position Y of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_pos_z",
            default_value="0.0",
            description="Position Z of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_roll",
            default_value="0.0",
            description="Roll orientation of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_pitch",
            default_value="0.0",
            description="Pitch orientation of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_yaw",
            default_value="0.0",
            description="Yaw orientation of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "use_composition",
            default_value="false",
            description="Use composition to start the robot_state_publisher node.",
        ),
        DeclareLaunchArgument(
            "use_base_descr",
            default_value="false",
            description="Launch base description.",
        ),
        DeclareLaunchArgument(
            "rs_compat",
            default_value="false",
            description="Enable RealSense compatibility mode.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )