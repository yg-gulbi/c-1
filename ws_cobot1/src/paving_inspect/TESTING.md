# 단차 검사 테스트 절차

## 0. 코드 넣기
```bash
mkdir -p ~/ws_cobot_pjt/ws_cobot1/src
unzip paving_inspect_v0.5.zip -d /tmp/c1 && cp -r /tmp/c1/ws_cobot1/src/* ~/ws_cobot_pjt/ws_cobot1/src/
```

## 1. 단위시험 (로봇·ROS 없이, 1분)
```bash
cd ~/ws_cobot_pjt/ws_cobot1/src
PYTHONPATH=paving_common:paving_inspect python3 -m pytest -q paving_common/test paving_inspect/test
```
32 passed 가 나와야 합니다.

## 2. 빌드
```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
export ROS_DOMAIN_ID=10
cd ~/ws_cobot_pjt/ws_cobot1
colcon build --packages-select paving_common paving_inspect
source install/setup.bash
```

## 3. 에뮬레이터 (virtual)
터미널 1:
```bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual
```
터미널 2 (결과 보기):
```bash
ros2 topic echo /paving/inspect/result
```
터미널 3:
```bash
ros2 run paving_inspect inspect_node --ros-args -p cells:="[1]"
```
확인: RViz에서 9번 칸(측정 첫 칸, X≈399.6, Y≈124.3) 위로 가서 두 점을 차례로 내려갑니다. virtual은 접촉을 흉내 내지 못하므로 결과가 MISSING(이유 below_limit, `probe.below_limit_as_missing: true`일 때) 또는 PROBE_TIMEOUT(이유 timeout)이면 정상입니다. 이동 경로와 높이만 봅니다.

## 4. 실기 준비 (한 번)
1. 비상정지 버튼을 손에 두고, 설정의 `probe.approach_vel`, `approach_acc`를 30으로 낮춥니다.
2. 티치펜던트에 닫은 RG2 손가락 끝을 TCP로 등록하고 이름을 `robot.tcp_name`에 넣습니다.
3. 손가락을 수직으로 세운 자세의 rx, ry, rz를 `area.tool_orient`에 넣습니다.
4. 인도 안쪽 모서리(X 362.083, Y 96.25)에 손가락을 손으로(조그) 대 보고 실제 x, y가 맵과 다르면 `area.origin_xy`, `x_axis_point_xy`를 고칩니다.
5. 1번 칸에 젠가를 놓고, 손가락을 젠가 윗면에 거의 닿게 조그해서 Z를 읽습니다. `calibrate.start_z` = 그 Z + 20, `calibrate.limit_z` = 그 Z − 20 으로 넣습니다.
6. 설정을 고쳤으면 다시 `colcon build` 하거나 `-p config:=<yaml 경로>` 로 직접 지정합니다.

## 5. 실기 시험 순서
| 단계 | 명령 | 기대 결과 |
| --- | --- | --- |
| 기준 측정 | `ros2 run paving_inspect inspect_node --ros-args -p mode:=calibrate` | 로그의 "judge.target_z 로 쓸 값"을 설정에 넣음 |
| 1칸 정상 | 1번 칸에 젠가, `-p cells:="[1]"` | PASS, 편차 ±0.3 mm 안쪽 |
| 반복성 | 같은 명령 5회 | 5회 편차 차이가 0.3 mm 이하인지 기록 |
| 높이 초과 | 젠가 아래 2 mm 받침 | STEP_FAIL, 편차 약 +2 |
| 기울어짐 | 한쪽 끝만 2 mm 받침 | STEP_FAIL (두 점 중 하나만 벗어남) |
| 빈 칸 | 1번 칸 젠가 제거 | MISSING (모래가 없으면 PROBE_TIMEOUT) |
| 전체 | 12칸 모두 놓고 옵션 없이 실행 | 12칸 결과와 CSV (`~/c1_logs/inspect/`) |

젠가가 모래에 박히면 `push_force_n`을 줄이고, 접촉을 못 잡으면 `contact_n`을 2~4 N 사이에서 조정합니다.
