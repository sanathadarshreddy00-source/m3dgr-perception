"""Launch C++ Lifecycle Livox preprocessing node, static extrinsic TF, and FAST-LIO2."""

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition

_EXTRINSIC_IMU_TO_LIDAR = {
    "mid360": ("-0.011", "-0.02329", "0.04412"),
    "avia": ("0.04165", "0.02326", "-0.0284"),
}


def _launch_setup(context: LaunchContext) -> list[object]:
    sensor = LaunchConfiguration("sensor").perform(context)
    stats_json_path = LaunchConfiguration("stats_json_path").perform(context)
    enable_fast_lio = LaunchConfiguration("enable_fast_lio").perform(context).lower() == "true"

    if sensor not in _EXTRINSIC_IMU_TO_LIDAR:
        raise ValueError(f"Unsupported sensor {sensor!r} (expected 'mid360' or 'avia')")

    pkg_share = FindPackageShare("m3dgr_livox_preprocess")
    prep_cfg = PathJoinSubstitution([pkg_share, "config", f"{sensor}.yaml"])
    tx, ty, tz = _EXTRINSIC_IMU_TO_LIDAR[sensor]

    prep_node = LifecycleNode(
        package="m3dgr_livox_preprocess",
        executable="livox_preprocess_node",
        name="m3dgr_livox_preprocess",
        namespace="",
        output="screen",
        parameters=[prep_cfg, {"stats_json_path": stats_json_path}],
    )

    on_start_configure = RegisterEventHandler(
        OnProcessStart(
            target_action=prep_node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(prep_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    )
                )
            ],
        )
    )

    on_configured_activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=prep_node,
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(prep_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"{sensor}_imu_to_lidar_tf",
        arguments=[
            "--x",
            tx,
            "--y",
            ty,
            "--z",
            tz,
            "--roll",
            "0",
            "--pitch",
            "0",
            "--yaw",
            "0",
            "--frame-id",
            f"{sensor}_imu",
            "--child-frame-id",
            f"{sensor}_lidar",
        ],
        output="screen",
    )

    actions: list[object] = [
        prep_node,
        on_start_configure,
        on_configured_activate,
        static_tf,
    ]

    if enable_fast_lio:
        actions.append(
            Node(
                package="fast_lio",
                executable="fastlio_mapping",
                name="fastlio_mapping",
                output="screen",
                parameters=[
                    f"/ws/configs/fast_lio2/{sensor}.yaml",
                    {"common.lid_topic": f"/livox/{sensor}/lidar_filtered"},
                ],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    """Build the launch description for live C++ Livox preprocessing and localisation."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sensor",
                default_value="mid360",
                description="Livox sensor to preprocess ('mid360' or 'avia')",
            ),
            DeclareLaunchArgument(
                "stats_json_path",
                default_value="",
                description="Optional path to write per-scan preprocessing latency JSON",
            ),
            DeclareLaunchArgument(
                "enable_fast_lio",
                default_value="true",
                description="Whether to launch FAST-LIO2 mapping alongside preprocessing",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
