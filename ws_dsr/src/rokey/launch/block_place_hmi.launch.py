# block_place_hmi.launch.py
# 제어 HMI(paving_hmi) + 적재대 잡기/놓기 작업 노드(block_place_stock)를 한 번에 띄운다.
# 작업 노드는 wait_hmi:=true 로 떠서, HMI 에서 [시작]을 눌러야 로봇이 움직인다.
#
# 준비 (한 번만): paving_hmi 는 ws_cobot1 워크스페이스에 있으므로 빌드해서 같이 source 해야 한다
#   cd ~/ws_cobot_pjt/c-1/ws_cobot1 && colcon build --packages-select paving_hmi
#
# 실행
#   source ~/ws_cobot_pjt/c-1/ws_dsr/install/setup.bash
#   source ~/ws_cobot_pjt/c-1/ws_cobot1/install/setup.bash
#   ros2 launch rokey block_place_hmi.launch.py                       # bringup 은 따로 켜 둔 상태
#   ros2 launch rokey block_place_hmi.launch.py bringup:=true         # bringup(real)까지 같이
#   ros2 launch rokey block_place_hmi.launch.py grip_depth:=30.0      # 잡는 깊이 바꿔서
#
# 인자
#   bringup     : true 면 m0609_rg2_bringup 을 real 로 같이 띄움 (기본 false)
#   host        : 로봇 IP (기본 192.168.1.100)
#   delay       : bringup 을 같이 띄울 때 작업 노드를 몇 초 뒤에 띄울지 (기본 15)
#   grip_depth  : 잡는 깊이 [mm] (기본: block_place_stock.py 의 GRIP_DEPTH)

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    try:
        get_package_share_directory("paving_hmi")
    except PackageNotFoundError:
        raise RuntimeError(
            "paving_hmi 패키지를 찾지 못함. 한 번 빌드하고 source 하세요:\n"
            "  cd ~/ws_cobot_pjt/c-1/ws_cobot1 && colcon build --packages-select paving_hmi\n"
            "  source ~/ws_cobot_pjt/c-1/ws_cobot1/install/setup.bash")

    actions = [Node(package="paving_hmi", executable="paving_hmi", output="screen")]

    params = {"wait_hmi": True}
    if arg("grip_depth"):
        params["grip_depth"] = float(arg("grip_depth"))
    task = Node(package="rokey", executable="block_place_stock", output="screen", parameters=[params])

    if arg("bringup").lower() == "true":
        bringup_launch = get_package_share_directory("m0609_rg2_bringup") + "/launch/bringup.launch.py"
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={"mode": "real", "host": arg("host")}.items()))
        delay = float(arg("delay"))
        actions.append(LogInfo(msg=f"bringup 을 띄우고 {delay:.0f}초 뒤에 작업 노드를 띄웁니다"))
        actions.append(TimerAction(period=delay, actions=[task]))   # 로봇 서비스가 뜬 뒤에
    else:
        actions.append(task)
    actions.append(LogInfo(msg="HMI 에서 [시작]을 누르면 작업을 시작합니다"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bringup", default_value="false", description="bringup(real)도 같이 띄울지"),
        DeclareLaunchArgument("host", default_value="192.168.1.100", description="로봇 IP"),
        DeclareLaunchArgument("delay", default_value="15", description="bringup 뒤 작업 노드 시작 지연 [s]"),
        DeclareLaunchArgument("grip_depth", default_value="", description="잡는 깊이 [mm], 비우면 코드 기본값"),
        OpaqueFunction(function=setup),
    ])
