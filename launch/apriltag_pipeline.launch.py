from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():

    container = ComposableNodeContainer(
        name='apriltag_pipeline_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        output='screen',

        composable_node_descriptions=[
            # ------------------ Image Rectification Node ------------------
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='image_rectify_node',

                remappings=[
                    ('image', '/x500/camera/image_raw'),
                    ('camera_info', '/x500/camera/camera_info'),
                    ('image_rect', '/x500/camera/image_rect'),
                ],

                parameters=[
                                {'use_sim_time': True},
                            ],
            ),

            # ------------------ AprilTag Detection Node ------------------
            ComposableNode(
                package='apriltag_ros',
                plugin='AprilTagNode',
                name='apriltag_node',

                remappings=[
                    ('image_rect', '/x500/camera/image_rect'),
                    ('camera_info', '/x500/camera/camera_info'),
                ],

                parameters=[
                                {'use_sim_time': True},

                                # ---- Tag config ----
                                {'family': '36h11'},
                                {'size': 1.0},
                                {'max_hamming': 0},

                                # ---- Pose ----
                                {'pose_estimation_method': 'pnp'},

                                # ---- Detector tuning ----
                                {'detector.threads': 2},
                                {'detector.decimate': 2.0},
                                {'detector.blur': 0.0},
                                {'detector.refine': True},
                                {'detector.sharpening': 0.25},
                            ],
            ),
        ]
    )

    return LaunchDescription([
        container,
    ])