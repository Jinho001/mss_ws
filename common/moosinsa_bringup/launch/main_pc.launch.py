"""
main_pc.launch.py
=================
Main PC에서 실행.

기동 노드:
  - moosinsa_orchestrator_node : HTTP 수신(port 8080) + /sshopy/move Action Client
  - robot_state_publisher       : /frontjet/joint_states → /tf (RViz용)
  - rviz2                       : 실시간 시각화

URDF: mycobot_description 패키지의 mycobot_280_pi_adaptive_gripper.urdf 사용

사용법:
  # 기본 실행
  ros2 launch moosinsa_bringup main_pc.launch.py

  # RViz 없이 실행
  ros2 launch moosinsa_bringup main_pc.launch.py rviz:=false

  # URDF 파일 직접 지정 (다른 모델 사용 시)
  ros2 launch moosinsa_bringup main_pc.launch.py \
    urdf_file:=mycobot_280_pi.urdf
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ── 파라미터 선언 ──────────────────────────────────────────────────────────
    urdf_file_arg = DeclareLaunchArgument(
        "urdf_file",
        default_value="mycobot_280_pi_adaptive_gripper.urdf",
        description="mycobot_description/urdf/mycobot_280_pi/ 하위 URDF 파일명",
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="RViz 실행 여부 (headless 환경에서는 false)",
    )

    urdf_file = LaunchConfiguration("urdf_file")
    rviz      = LaunchConfiguration("rviz")

    # ── URDF 경로 ──────────────────────────────────────────────────────────────
    urdf_dir = os.path.join(
        get_package_share_directory("mycobot_description"),
        "urdf",
        "mycobot_280_pi",
    )

    robot_description = ParameterValue(
        Command(["cat ", urdf_dir, "/", urdf_file]),
        value_type=str,
    )

    # ── RViz config 경로 ───────────────────────────────────────────────────────
    rviz_config = os.path.join(
        get_package_share_directory("moosinsa_bringup"),
        "rviz",
        "frontjet.rviz",
    )

    # ── 노드 정의 ──────────────────────────────────────────────────────────────
    orchestrator_node = Node(
        package="moosinsa_service",
        executable="orchestrator_node",
        name="moosinsa_orchestrator_node",
        output="screen",
        emulate_tty=True,
    )

    # Main PC의 rsp는 Control PC가 발행하는 /frontjet/joint_states를 구독
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="front_jet_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
        remappings=[
            ("/joint_states", "/frontjet/joint_states"),
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        urdf_file_arg,
        rviz_arg,
        orchestrator_node,
        robot_state_publisher_node,
        rviz_node,
    ])