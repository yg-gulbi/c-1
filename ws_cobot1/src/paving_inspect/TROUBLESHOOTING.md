# 단차 검사(paving_inspect) 트러블슈팅 기록

- 기간: 2026-12-11 16:57 ~ 17:23 (KST)
- 환경: Ubuntu, ROS 2 Jazzy, 두산 드라이버 `~/ws_cobot_pjt/ws_dsr`, 코드 `~/c-1/ws_cobot1`, 에뮬레이터 `doosanrobot/dsr_emulator:3.0.1`
- 목표: virtual 모드에서 `inspect_node`로 1번 칸(X 400.5, Y 110.4)을 접촉 측정하는 흐름 확인

## 버전 이력

| 버전 | 바뀐 점 | 보관 위치 |
| --- | --- | --- |
| v0.1 | 첫 초안. 교시 2점으로 작업 영역 지정, 젠가 75×25×15, 줄눈 2 mm | `code/archive/paving_inspect_v0.1.zip` |
| v0.2 | 저장소 작업맵(`docs/parts/system/작업맵`) 좌표 반영, 젠가 75×24×14, 인도 가운데 정렬·넘침 거부, TESTING.md | `code/archive/paving_inspect_v0.2.zip` |
| v0.3 | 문제 2 수정 (`DR_init` 이름 맹글링) | `code/archive/paving_inspect_v0.3.zip` |
| v0.4 | 문제 5 대응 (tool/tcp 건너뛰기, AUTONOMOUS 전환, 단계별 로그) | `code/archive/paving_inspect_v0.4.zip` |
| v0.5 | 문제 6 수정 (시작 시 `movej` 준비 자세, `movel` 결과·도착 위치 확인, 실패 시 중단) | `code/paving_inspect_v0.5.zip` |

보관본 v0.1~v0.3은 압축을 새 버전으로 덮어쓰면서 원본이 지워져, 수정 내용을 거꾸로 적용해 다시 만든 것입니다. 단위시험 결과(v0.1 29개, v0.2·v0.3 31개 통과)는 당시와 같습니다.

---

## 1. `ModuleNotFoundError: No module named 'dsr_msgs2'`

| 항목 | 내용 |
| --- | --- |
| 증상 | `ros2 run paving_inspect inspect_node` 실행 직후 `DSR_ROBOT2.py`의 `from dsr_msgs2.msg import *`에서 중단 |
| 원인 | 두산 드라이버는 `~/ws_cobot_pjt/ws_dsr`에 빌드되어 있는데, 실행 터미널에서 그 워크스페이스를 source하지 않음. 안내문은 `~/c-1/ws_dsr`를 source하라고 했지만 그쪽은 빌드되지 않은 상태 |
| 해결 | 실행 터미널마다 `source /opt/ros/jazzy/setup.bash` → `source ~/ws_cobot_pjt/ws_dsr/install/setup.bash` → `source ~/c-1/ws_cobot1/install/setup.bash` 순서로 source |
| 교훈 | 워크스페이스가 둘(드라이버용, 프로젝트용)이면 source 순서를 한 스크립트로 묶어 둔다. 안내문의 경로는 사용자 PC의 실제 경로로 확인한 뒤 쓴다 |

## 2. `AttributeError: 'NoneType' object has no attribute 'create_client'` (v0.2 → v0.3)

| 항목 | 내용 |
| --- | --- |
| 증상 | `_robot_id =`, `_robot_model =`가 빈 값으로 찍히고 `DSR_ROBOT2` import 중 `g_node`가 None이라 중단 |
| 원인 | `RobotIO` 클래스 안에서 `DR_init.__dsr__id = robot_id`로 썼음. 파이썬은 클래스 본문 안의 `__이름`을 `_RobotIO__dsr__id`로 바꾸므로(이름 맹글링) `DR_init.__dsr__id`가 설정되지 않음 |
| 해결 | `setattr(DR_init, '__dsr__id', robot_id)` 형태로 변경 (`__dsr__model`, `__dsr__node`도 같음). 수정 뒤 `_robot_id =dsr01`, `_robot_model =m0609` 확인 |
| 교훈 | 두산 예제처럼 모듈 맨 위에서 쓰던 코드를 클래스로 옮길 때 이중 밑줄 속성은 `setattr`로 넣는다. 단위시험은 가짜 로봇만 써서 이 문제를 잡지 못했으므로, `DR_init` 설정값을 확인하는 import 시험을 추가할 것 |

## 3. 브링업 `Connect Failed Please check network state : Timeout`

| 항목 | 내용 |
| --- | --- |
| 증상 | `sodvir`(= `ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual host:=127.0.0.1 port:=12345 model:=m0609`) 실행 시 `dsr_hw_interface2: Connecting failure.. retry..` 반복 |
| 원인 | 에뮬레이터 컨테이너가 떠 있지 않음. `docker ps`가 비어 있었고, 이미지(`doosanrobot/dsr_emulator:3.0.1`)는 설치되어 있었음. 팀 런치가 에뮬레이터를 자동으로 켜지 않는 것으로 추정 (미확인) |
| 해결 | `docker run -dit --rm --name dsr01_emulator -p 12345:12345 doosanrobot/dsr_emulator:3.0.1`로 직접 띄운 뒤 `sodvir` 재실행 |
| 교훈 | virtual 모드는 "브링업 + 에뮬레이터 컨테이너" 두 개가 필요하다. 시작 전에 `docker ps`로 컨테이너부터 확인한다 |

## 4. 다른 팀원의 실기 테스트와 ROS 통신이 섞임

| 항목 | 내용 |
| --- | --- |
| 증상 | 노드·서비스 목록이 꼬이는 현상. 같은 시간에 다른 팀원이 실제 로봇으로 테스트 중 |
| 원인 | 팀 PC가 같은 디스커버리 서버와 도메인을 쓰고 있어, 같은 이름 `dsr01`의 노드와 서비스가 서로 보임. 내 검사 노드가 실제 로봇 쪽 서비스에 붙을 위험이 있음 |
| 해결 | 브링업·echo·검사 노드의 모든 터미널에서 `unset ROS_DISCOVERY_SERVER`, `unset ROS_SUPER_CLIENT`, `export ROS_DOMAIN_ID=77`, `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`(또는 `ROS_LOCALHOST_ONLY=1`), `ros2 daemon stop && ros2 daemon start`. 이후 `/dsr01/dsr_controller2/motion/move_line`, `/system/set_robot_mode` 서비스 확인 |
| 교훈 | 에뮬레이터 시험은 팀 네트워크와 분리한 도메인에서 한다. 실기와 같은 로봇 이름을 쓰므로 분리하지 않으면 안전 문제가 된다. 팀 공통 규칙(실기 도메인 번호, 시험용 도메인 번호)을 정해 둘 것 |

## 5. 노드는 떴는데 RViz에서 로봇이 움직이지 않고 로그도 없음 (v0.3 → v0.4)

| 항목 | 내용 |
| --- | --- |
| 증상 | 서비스 연결은 확인됐지만 `inspect_node` 실행 후 로봇이 움직이지 않고, 어디서 멈췄는지 알 수 있는 로그가 없음 |
| 원인 (가설) | ① 시작 시 `set_tool("Tool Weight_1")`, `set_tcp("GripperDA_v1")`를 호출하는데 에뮬레이터에 그 이름이 등록되어 있지 않아 멈췄을 가능성 ② 로봇 모드가 AUTONOMOUS가 아니어서 이동 명령이 거부됐을 가능성. 로그가 없어 어느 쪽인지 확정하지 못함 |
| 조치 | v0.4: tool/tcp 이름이 빈 값이면 건너뛰고 설정 기본값을 빈 값으로 변경, 시작 시 `set_robot_mode(ROBOT_MODE_AUTONOMOUS)`, 설정 파일·모드 전환·현재 위치·모든 `movel` 목표·그리퍼·접촉 측정 시작과 결과를 로그로 출력 |
| 검증 | v0.4 로그로 ①②는 원인이 아님을 확인(모드 전환·로그 정상). 실제 원인은 6번 항목 |
| 교훈 | 로봇을 움직이는 코드는 처음부터 단계마다 로그를 남긴다. 로그가 없으면 "멈춤"의 위치를 좁힐 수 없다 |

## 6. 로그는 찍히는데 RViz에서 로봇이 그대로, 모든 측정이 PROBE_TIMEOUT (v0.4 → v0.5)

| 항목 | 내용 |
| --- | --- |
| 증상 | 시작 위치 x=0, y=6.2, z=1035 (관절 6개 모두 0°, 팔이 위로 곧게 선 자세). 각 `movel`이 0.1초 만에 끝나고 컨트롤러 알람 level 2 / group 2 / index 3509 발생. 이후 접촉 측정이 전부 타임아웃. `Set Robot Mode Service is not available` 대기 로그가 2번 나옴 |
| 원인 | 관절이 모두 0°인 자세는 특이점(손목·팔꿈치가 일직선)이라 직선 보간 `movel`을 컨트롤러가 거부함(알람 3509의 정확한 의미는 매뉴얼로 미확인, 증상으로 추정). 코드는 `movel`의 반환값(-1)을 보지 않아 실패를 모르고 다음 단계로 넘어감 |
| 해결 | v0.5: ① 설정 `robot.home_j`(기본 [0,0,90,0,90,0])로 시작 시 `movej` 이동 후 `movel` 시작 ② `movel`·`movej` 반환값 확인, `movel` 후 `get_current_posx`로 도착 위치를 목표와 비교(2 mm 초과 차이면 예외) ③ 이동 실패 시 검사 중단(단위시험 추가, 32개) |
| 참고 | `set_robot_mode` 대기 로그 2번은 노드 시작 직후 서비스 탐색이 늦어서 생기는 것으로, 이후 모드 전환이 성공하면 무시해도 됨 |
| 교훈 | 이동 명령은 반환값과 도착 위치를 반드시 확인한다. 시작 자세는 관절 이동으로 정해진 준비 자세를 먼저 잡는다 |
