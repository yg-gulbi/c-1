# block_place_hmi.launch.py
# 제어 HMI(paving_hmi) + 적재대 잡기/놓기 작업 노드(block_place_stock) + 관제 웹 대시보드를 한 번에 띄운다.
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
#   ros2 launch rokey block_place_hmi.launch.py web:=false            # 웹 대시보드 없이
# 어느 폴더에서 실행해도 됨 (위 두 setup.bash 를 source 한 터미널이면 됨)
#
# 인자
#   bringup     : true 면 m0609_rg2_bringup 을 real 로 같이 띄움 (기본 false)
#   host        : 로봇 IP (기본 192.168.1.100)
#   delay       : bringup 을 같이 띄울 때 작업 노드를 몇 초 뒤에 띄울지 (기본 15)
#   grip_depth  : 잡는 깊이 [mm] (기본: block_place_stock.py 의 GRIP_DEPTH)
#   web         : 관제 웹 대시보드(backend/app/main.py)도 띄울지 (기본 true)
#   web_port    : 웹 포트 (기본 8000) -> 같은 Wi-Fi 에서 http://<노트북 IP>:8000
#   repo        : 저장소(c-1) 경로. 비우면 이 패키지 설치 위치에서 찾음 (ws_dsr/install/rokey/share/rokey 에서 5단계 위)

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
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

    if arg("web").lower() == "true":
        repo = arg("repo") or os.path.normpath(os.path.join(get_package_share_directory("rokey"), *[".."] * 5))
        web_main = os.path.join(repo, "backend", "app", "main.py")
        if not os.path.isfile(web_main):
            raise RuntimeError(f"웹 대시보드 파일이 없음: {web_main}\n"
                               f"  repo:=<c-1 저장소 경로> 로 알려 주거나 web:=false 로 끄세요")
        actions.append(ExecuteProcess(cmd=["python3", web_main, "--ros-args", "-p", f"port:={arg('web_port')}"],
                                      name="paving_web", output="screen"))
        actions.append(LogInfo(msg=f"관제 웹: http://<노트북 IP>:{arg('web_port')} (읽기 전용)"))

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
        DeclareLaunchArgument("web", default_value="true", description="관제 웹 대시보드도 띄울지"),
        DeclareLaunchArgument("web_port", default_value="8000", description="관제 웹 포트"),
        DeclareLaunchArgument("repo", default_value="", description="c-1 저장소 경로 (비우면 자동)"),
        OpaqueFunction(function=setup),
    ])
