from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DETECTOR_PKG = 'human_detector'        # ament_python package
DETECTOR_EXE = 'person_detector'       # console_scripts name in human_detector/setup.py
NAV_PKG = 'warehouse_navigation'       # ament_cmake package
NAV_EXE = 'warehouse_nav'              # add_executable() name in CMakeLists.txt


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    delay = LaunchConfiguration('detector_startup_delay')

    detector = Node(
        package=DETECTOR_PKG,
        executable=DETECTOR_EXE,
        name='person_detector',
        output='screen',
        emulate_tty=True,   # makes Python logs show up live in the terminal
        parameters=[{'use_sim_time': use_sim_time}],
        # Same as: OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 ... ros2 run ...
        additional_env={
            'OMP_NUM_THREADS': '2',
            'OPENBLAS_NUM_THREADS': '1',
            'MKL_NUM_THREADS': '1',
            'OMP_WAIT_POLICY': 'PASSIVE',
        },
    )

    warehouse_nav = Node(
        package=NAV_PKG,
        executable=NAV_EXE,
        name='warehousenav',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Camera viewer, opened on the detector's annotated debug image
    image_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='rqt_image_view',
        arguments=[LaunchConfiguration('view_topic')],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('view_topic', default_value='/detections_image'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('detector_startup_delay', default_value='15.0'),

        detector,
        image_view,
        LogInfo(msg='person_detector started, waiting before launching warehouse_nav...'),

        # Wait for YOLO to load (and download weights on first run), then start navigation
        TimerAction(
            period=delay,
            actions=[
                LogInfo(msg='Starting warehouse_nav'),
                warehouse_nav,
            ],
        ),
    ])