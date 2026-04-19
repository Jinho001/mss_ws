"""
MSS SShopy 통합 브링업 런치 파일
사용법:
  ros2 launch sshopy_controller sshopy_bringup.launch.py namespace:=sshopy1 map:=/path/to/map.yaml

이 런치 파일은 다음을 한 번에 실행합니다:
  1. pinky_bringup (모터 드라이버, 라이다, 로봇 모델)
  2. pinky_navigation (AMCL 로컬라이제이션 + Nav2)
  3. sshopy_controller (MSS 시나리오 제어 노드)

핵심: namespace 파라미터를 통해 TF 프레임과 토픽이 자동으로 격리됩니다.
      sshopy1/odom, sshopy1/base_footprint, sshopy2/odom ... 등으로 분리됨.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushROSNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ── 런치 인자 선언 ──────────────────────────────────────────────
    ns_arg = DeclareLaunchArgument(
        'namespace',
        default_value='sshopy1',
        description='로봇 네임스페이스 (sshopy1 / sshopy2 / sshopy3)'
    )
    map_arg = DeclareLaunchArgument(
        'map',
        default_value='',
        description='맵 yaml 파일 절대 경로'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='시뮬레이션 시간 사용 여부'
    )

    namespace    = LaunchConfiguration('namespace')
    map_path     = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # ── 공유 경로 ────────────────────────────────────────────────────
    pinky_bringup_share    = FindPackageShare('pinky_bringup')
    pinky_navigation_share = FindPackageShare('pinky_navigation')
    sshopy_ctrl_share      = FindPackageShare('sshopy_controller')

    # ── 1) pinky_bringup: 모터 + 라이다 + 로봇 모델 ─────────────────
    pinky_bringup_launch = GroupAction([
        PushROSNamespace(namespace),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                PathJoinSubstitution([pinky_bringup_share, 'launch', 'bringup_robot.launch.xml'])
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'namespace': namespace,
            }.items(),
        ),
    ])

    # ── 2) Nav2: AMCL 로컬라이제이션 + 경로 계획/추종 ───────────────
    #   ★ namespace를 전달하여 프레임 이름이 자동으로 격리됨
    #     bringup_launch.xml 내부의 push-ros-namespace가 이를 처리함
    nav2_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([pinky_navigation_share, 'launch', 'bringup_launch.xml'])
        ),
        launch_arguments={
            'namespace':     namespace,
            'map':           map_path,
            'use_sim_time':  use_sim_time,
            'autostart':     'True',
        }.items(),
    )

    # ── 3) sshopy_controller: MSS 시나리오 제어 노드 ─────────────────
    sshopy_node = Node(
        package='sshopy_controller',
        executable='sshopy_node',
        name='sshopy_node',
        namespace=namespace,
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        ns_arg,
        map_arg,
        use_sim_time_arg,
        pinky_bringup_launch,
        nav2_launch,
        sshopy_node,
    ])
