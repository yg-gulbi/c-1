# paving_inspect · 단차 검사 (SR-F11~F13)

젠가 윗면을 닫은 RG2 손가락 끝으로 눌러 접촉 Z를 재고, 모든 칸을 잰 뒤 **측정점 Z 평균 ± 1.5 mm** 안이면 합격으로 판정합니다 (고정 `target_z`는 측정 높이와 젠가 없음 판정에만 씀). 모든 길이는 mm입니다.

## 구성
| 파일 | 역할 | 로봇 필요 |
| --- | --- | --- |
| `paving_common/geometry.py` | 교시 2점으로 작업 영역 좌표(u, v) → 베이스 좌표, 이동 좌표 검증(SR-S06) | 아니요 |
| `paving_common/robot_io.py` | DSR_ROBOT2 래퍼: movel, 그리퍼 DO, `probe_z` 힘 감지 접촉 측정 | 예 |
| `paving_common/fake_robot.py` | 로봇 없이 흐름을 시험하는 가짜 로봇 | 아니요 |
| `layout.py` | 4×3 배치 → 칸과 측정점(젠가마다 중심 ±`probe_offsets_u` 두 점, 지금 ±10 mm) | 아니요 |
| `step_eval.py` | 점·칸 판정: PASS / STEP_FAIL / MISSING / PROBE_TIMEOUT | 아니요 |
| `calibration.py` | 기준 측정 결과(윗면·바닥·두께) 계산, 저장·불러오기 | 아니요 |
| `decision.py` | 작업자 선택(터미널·자동), 질문·답·설치 결과 메시지 형식 | 아니요 |
| `inspector.py` | 검사 순서 실행(줄마다 방향 교대), 요약, CSV 기록 | 아니요 |
| `topics.py` | 토픽 이름 상수 (HMI 연동 이름은 여기 한 곳) | 아니요 |
| `hmi_state.py` | HMI로 보내는 상태 JSON(`/paving/inspect_result`), 요청·답 해석, 칸 번호 → HMI 위치 인덱스 | 아니요 |
| `inspect_node.py` | ROS2 노드: 요청 대기(기본) 또는 한 번 실행(`once:=true`) | 예 |

## 칸 번호 (`layout.numbering: ui`, HMI와 같음)
HMI(`paving_hmi/protocol.py` `install_order`)의 설치 순서 번호를 그대로 씁니다. 로봇에서 가장 먼 줄(Y가 큰 쪽)이 r=0이고, 줄마다 지그재그, 줄 안의 첫 칸(c=0)은 로봇 쪽입니다. 위에서 본 그림(로봇은 아래, +X가 위, +Y가 왼쪽):

```
            Y≈175   Y≈150   Y≈124
X≈625     │   4  │   5  │  12  │   ← 로봇에서 먼 쪽
X≈550     │   3  │   6  │  11  │
X≈475     │   2  │   7  │  10  │
X≈400     │   1  │   8  │   9  │   ← 로봇 쪽 (벽 W03)
          바깥 벽 쪽          도로 쪽          ● 로봇
          (r=0)    (r=1)    (r=2)
```
- 결과·CSV의 `row`, `col`도 이 기준입니다(`row` 0 = Y≈175 줄, `col` 0 = 로봇 쪽). HMI 인덱스 = row × cols + col.
- 측정 순서는 번호와 상관없이 이동이 짧은 순서: 9 → 10 → 11 → 12 → 5 → 6 → 7 → 8 → 1 → 2 → 3 → 4.
- `numbering: legacy`면 예전 번호(도로 쪽 줄 1~4, 로봇 쪽부터)입니다.

## 판정
- 기준 Z = 젠가가 있는 측정점의 평균 (`judge.reference: mean`, `fixed`로 바꾸면 target_z 기준).
- 점: |Z − 기준 Z| ≤ 1.5 → 합격 (`judge.tolerance`, 12-12 변경, 이전 2.0). 편차가 정확히 1.5이면 `judge.boundary_inclusive: true`(기본)일 때 합격, `false`면 불합격. target_z보다 8 mm 넘게 낮으면 젠가 없음(평균에서 뺌). 최저 높이(target_z − search_depth)까지 내려가도 아무것도 닿지 않으면 젠가 없음(`probe.below_limit_as_missing: true`, 기록 Z는 최저 높이, 이유 below_limit). 시간 초과·통신 오류·범위 밖 좌표만 측정 실패(평균에서 뺌, 작업자에게 retry/skip/stop을 물음).
- 기울기(12-12 추가): 같은 칸의 유효한 두 점 Z 차이(`tilt_mm`)가 `judge.tilt_tol_mm`(2.0)보다 크면 두 점이 모두 평균 ±tolerance 안이어도 STEP_FAIL입니다. 평균이 두 점 사이에 있으면 기울어진 블록을 평균 기준만으로는 못 잡기 때문입니다(실기 3번 칸 -9.68/-12.58, 차이 2.9 mm). 0이면 기울기를 보지 않습니다. 불합격 사유는 `fail_reason`에 `step`(평균 편차) / `tilt`(기울기) / `step+tilt`로 남습니다.
- 이웃 칸(12-12 추가): 상하좌우로 붙은 칸끼리(대각선 제외, 위치 기준) 칸 높이(두 점 판정 높이 평균) 차이가 `judge.neighbor_tol_mm`(2.0)보다 크면, 둘 중 기준 평균에서 더 먼 칸(같으면 높은 칸)을 STEP_FAIL(사유 `neighbor`, 다른 사유와 `step+neighbor`처럼 조합)로 합니다. 빈칸·측정 실패 칸, 이번 실행에서 안 잰 칸은 비교하지 않습니다. 0이면 끕니다. 기록: `neighbor_max_diff_mm`, `neighbor_detail`("칸 N과 x.xx mm"). 이웃보다 높아서 걸린 칸은 repress 대상, 낮아서 걸린 칸은 replace 필요로 기록합니다. repress 뒤 재판정 때 이웃 검사도 다시 합니다(같은 기준 평균, 이웃은 최신 높이).
- 하강이 힘 없이 끝났을 때: `target_z − missing_below`보다 낮은 곳(빈칸 바닥 영역)에서 끝났으면 rest_contact(접촉으로 인정), 그보다 위에서 끝났으면 `early_stop`으로 보고 같은 점을 한 번 더 잽니다. 또 그러면 측정 실패(retry/skip/stop 질문)입니다. repress 재측정이 두드리기 전보다 `tap.invalid_rise_mm`(1 mm) 넘게 높으면 한 번 더 재고, 그래도면 무효로 보고 두드리기를 멈춥니다(`repress_invalid_probe: true`, STEP_FAIL 유지).
- 순응제어(Z 강성 200 N/m)라 바닥에 닿아도 힘이 `contact_n`(3 N)에 못 미칠 수 있습니다. 최저 높이까지 명령 이동이 끝났을 때 실제 Z가 최저 높이 + `probe.rest_margin_mm`(2 mm)보다 위에 멈춰 있으면 그 높이를 접촉으로 봅니다(이유 `rest_contact`). 바닥이면 8 mm 규칙에 따라 MISSING이 됩니다.
- 판정은 모든 칸을 잰 뒤에 나옵니다. 칸마다 `{"type": "measured"}`가 먼저 발행되고, 끝나면 `{"type": "cell"}`, `{"type": "summary"}`(ref_z_mm 포함)가 나옵니다. `cells`로 일부 칸만 재면 그 칸들의 평균이 기준이 됩니다.
- 칸: 두 점 모두 합격이면 PASS, 둘 다 젠가 없음이면 MISSING, 하나라도 측정 실패면 PROBE_TIMEOUT, 나머지는 STEP_FAIL(기울어짐 포함).

## HMI 연동 (12-12, 재고 노드 `paving_stock`과 같은 방식)
자세한 형식과 HMI 쪽에 합의할 것은 [HMI_INTERFACE.md](HMI_INTERFACE.md)에 있습니다. 모두 `std_msgs/String`(JSON)입니다.

| 토픽 | 방향 | 내용 |
| --- | --- | --- |
| `/paving/inspect_request` | 구독 | 검사 요청 `{"cells": [9,10,11,12], "tol": 1.5}` (둘 다 생략 가능: 전체 칸, yaml 허용치). 검사 중 온 요청은 무시 |
| `/paving/inspect_result` | 발행 | 상태 전체(`state`, `current`, `dz`, `judge`, `status`, `reasons`, `ask` ...). TRANSIENT_LOCAL depth 1, 칸 측정·판정마다 + 1초마다 |
| `/paving/inspect_decision` | 구독 | 작업자 답 `{"id": ask id, "cell": 9, "choice": "repress"}` |
| `/paving/install_result` | 구독 | 설치 결과 `{"cell_id": 3, "status": "PLACED"}` (예전 `/paving/install/result`도 받음) |

- 노드 파라미터 `once`(기본 false): false면 홈 이동·그리퍼 닫기 뒤 요청을 기다리고, 답은 HMI로 받습니다. true면 예전처럼 `cells`로 한 번 실행하고 끝나며, 답은 `decision.source`(기본 terminal)로 받습니다.
- 예전 칸별 이벤트(`/paving/inspect/result`의 `measured`, `cell`, `need_decision`, `summary`)도 기록용으로 계속 발행합니다. 예전 답 `/paving/cmd` `inspect_decision`도 받지만 deprecated입니다.

```bash
ros2 run paving_inspect inspect_node                                   # 요청 대기
ros2 topic pub --once /paving/inspect_request std_msgs/String "{data: '{\"cells\": [9, 10, 11, 12]}'}"
ros2 topic echo /paving/inspect_result
ros2 topic pub --once /paving/inspect_decision std_msgs/String "{data: '{\"id\": 1, \"cell\": 9, \"choice\": \"repress\"}'}"
```

## 작업자 선택·설치 결과 (예전 형식, 기록·호환용)
모두 `std_msgs/String`(JSON)입니다. 불합격 선택지 이름은 HMI(`paving_hmi` STEP_FAIL 알람)와 같은 `repress` / `replace` / `accept`입니다.

| 토픽 | 방향 | 내용 |
| --- | --- | --- |
| `/paving/inspect/result` | 발행 | `measured`, `cell`, `summary`, 그리고 선택이 필요할 때 `need_decision` |
| `/paving/cmd` | 구독 | 작업자 답 `inspect_decision` (deprecated, `/paving/inspect_decision`과 같이 받음) |
| `/paving/install/result` | 구독 | 설치 결과 (deprecated 이름, `/paving/install_result`와 같이 받음). `once:=true`면 검사 시작 전 1초 동안 받은 값, 요청 대기면 요청 때까지 받은 값을 씁니다 |

```json
{"type": "need_decision", "alarm": "STEP_FAIL", "cell_id": 3, "options": ["repress", "replace", "accept", "stop"]}
{"type": "need_decision", "alarm": "PROBE_TIMEOUT", "cell_id": 3, "point": 0, "options": ["retry", "skip", "stop"]}
{"cmd": "inspect_decision", "cell_id": 3, "alarm": "STEP_FAIL", "choice": "repress"}
{"cell_id": 3, "status": "PLACED"}
```
- 답은 `cell_id`와 `alarm`이 질문과 같고 `choice`가 선택지에 있을 때만 받습니다.
- 측정 실패(PROBE_TIMEOUT, 측정 중 바로 물음): `retry` 같은 점 다시 측정(`decision.max_probe_retry`회까지, 넘으면 묻지 않고 skip) / `skip` 측정 실패로 둠 / `stop` 검사 중단(남은 칸을 재지 않고, 이미 잰 칸만 판정, 더 묻지 않음).
- 불합격(STEP_FAIL, 모든 칸 판정 뒤 칸마다 물음): `repress` 톡톡 두드려 넣고 다시 측정 / `replace` 빼고 다시 설치 요청(설치 쪽에서 처리, 상태 유지) / `accept` 작업자 승인(상태는 STEP_FAIL, `accepted: true`) / `stop` 남은 질문 중단. 칸의 `cell` 결과는 답을 반영한 뒤 발행합니다.
- `repress` (두드려 넣기, `tap` 설정):
  - 평균보다 높은 점(편차 > tolerance)이 있는 칸, 또는 기울기로 불합격이고 높은 점이 평균보다 위인 칸만 합니다(높은 쪽을 칩니다). 재측정 합격은 평균 ±tolerance와 기울기 ≤ tilt_tol_mm를 모두 만족할 때입니다. 낮은 쪽만 벗어난(꺼진) 칸은 두드리지 않고 note "꺼진 블록은 repress 불가 → replace 필요"를 남깁니다.
  - 가장 높은 측정점 위 `lift_mm`(10 mm)에서 순응제어(Z 5000 N/m)를 켜고, `depth_mm`(4 mm) 아래까지 `vel`(150 mm/s, `acc` 1000 mm/s²)로 내려갔다 바로 올라오기를 `count`(5)번 합니다. 그다음 같은 두 점을 다시 재서 판정합니다. 이것이 한 라운드이고 최대 `max_rounds`(3)번 합니다.
  - 평균(기준 Z)은 다시 계산하지 않고 처음 값을 그대로 씁니다.
  - 합격하면 PASS(`repressed: true`). `max_rounds`를 다 해도 불합격이면 `INSERT_FAIL`(`insert_fail_reason: no_improve`). 한 타격 중 힘 변화가 `max_force_n`(40 N)을 넘으면 그 타격만 바로 들어 올리고 다음 타격을 계속하며(`repress_over_force` 횟수), `abort_force_n`(80 N)을 넘으면 즉시 멈추고 `INSERT_FAIL`(`abort_force`)입니다. 라운드마다 반드시 다시 재고, 라운드별 기록은 `repress_detail`과 로그에 남습니다(다시 묻지 않음).
  - 결과·CSV: `repressed`, `repress_rounds`, `repress_taps`, `repress_peak_force_n`, `z_before_points_mm`, `z_after_points_mm`. summary: `INSERT_FAIL` 수, `repressed_cells`.
  - 단단한 바닥 위 나무 젠가는 두드려도 내려가지 않으므로, 시험대에서는 동작·안전(힘 한계)만 확인할 수 있습니다.
- 설치 결과가 `FAILED`·`SKIPPED`인 칸은 재지 않고 `MISSING`(`missing_source: "install"`)으로 둡니다. 측정으로 젠가가 없다고 본 칸은 `missing_source: "probe"`입니다.
- 판정 Z(12-12): `judge.height_source: contact`(기본)면 힘이 `contact_n`을 넘은 순간 Z로 판정합니다. 칼라스톤 위에서는 측정 힘에 블록이 0.2~1 mm 눌려서, 멈춘 뒤 Z는 칸마다 눌림량이 달라 판정이 흔들리기 때문입니다. `settled`면 예전처럼 멈춘 뒤 Z입니다. `z_points_mm`는 판정에 쓴 Z, `z_settled_points_mm`는 멈춘 뒤 Z입니다.
- 결과·CSV의 `z_contact_points_mm`는 힘이 `contact_n`을 넘은 순간(멈추기 전) 읽은 Z, `sink_points_mm` = z_contact − z(멈추고 0.3 s 뒤 Z)입니다. 블록이 눌려 내려간 양을 보려는 기록입니다. summary의 `max_sink_mm`는 그 최댓값입니다.
- 결과·CSV에 `missing_source`, `install_status`, `operator_action`, `accepted`, `note` 열이 있고, summary에 `stopped`, `stop_reason`, `operator_actions`(선택별 칸 수), `operator_action_cells`, `missing_install`이 있습니다.
- 답을 받는 방법은 실행 파라미터 `decision_source`로 정합니다: `hmi`(요청 대기 기본, `/paving/inspect_decision` 대기, `topic`도 같은 뜻, `timeout_s` 0이면 무한 대기, 넘으면 `on_timeout`) / `terminal`(터미널에서 번호 입력, `once:=true` 기본) / `auto`(`auto_choices`).

```bash
ros2 run paving_inspect inspect_node --ros-args -p once:=true -p cells:="[9,10,11,12]"   # 터미널 선택
```

## 처음 실행 순서
1. 티치펜던트에 닫은 RG2 손가락 끝을 TCP로 등록하고 `robot.tcp_name`에 이름을 적습니다.
2. 작업 영역: `area`는 저장소 `docs/parts/system/작업맵/AI_절대좌표.json`의 왼쪽 인도 안쪽선(로봇 베이스 기준)으로 채워 두었습니다. 배치는 인도 가운데에 자동으로 놓이고, 넘치면 실행을 거부합니다. 작업맵은 설계값이라 origin 모서리에 손가락을 대서 실제 x, y를 확인하고, `tool_orient`(수직 자세)를 교시합니다.
3. 기준 측정 (`mode:=calibrate`, SR-F02):
   1. `calibrate.points_uv` 자리(지금 9번 칸: 도로 쪽 줄 Y≈124, 로봇 쪽)에 기준 젠가를 올바르게 놓고 실행하면 `calibrate.points_uv`에서 윗면 Z(top_z)를 잽니다.
   2. 터미널에 `기준 젠가를 빼고 Enter (건너뛰려면 s)`가 나오면 젠가를 빼고 Enter를 누릅니다. 같은 자리에서 바닥 Z(floor_z)를 재고(최저 `calibrate.floor_limit_z`), 두께 = top_z − floor_z를 계산합니다. 두께가 `layout.block.thickness`와 1 mm 넘게 다르면 경고합니다.
   3. 결과(time, top_z, floor_z, thickness, points_uv, tcp_name)를 `calibrate.save_path`(기본 `~/c1_logs/inspect/calibration.yaml`)에 저장합니다. 윗면이나 바닥 측정이 실패하면 저장하지 않습니다.
   4. 검사에 쓰려면 `judge.calibration_file`에 저장 경로를 넣습니다. 검사 시작 때 그 파일의 top_z로 `judge.target_z`를 덮어쓰고 로그에 남깁니다. 파일을 못 읽으면 경고하고 설정의 target_z를 씁니다. 비워 두면(`""`) 설정의 target_z를 그대로 씁니다.
4. 먼저 `once:=true -p cells:="[1]"`로 한 칸만 검사해 보고, 전체를 실행합니다.

```bash
colcon build --packages-select paving_common paving_inspect
ros2 run paving_inspect inspect_node --ros-args -p mode:=calibrate
ros2 run paving_inspect inspect_node --ros-args -p once:=true -p cells:="[1]"
ros2 run paving_inspect inspect_node --ros-args -p once:=true
```

## 단위시험 (로봇 없이)
```bash
cd ws_cobot1/src
PYTHONPATH=paving_common:paving_inspect python3 -m pytest -q paving_common/test paving_inspect/test
```

## 실기에서 확인할 것
- RG2 DO 번호(닫기 DO1, 열기 DO2)는 구성도 기준이라 실기에서 확인이 필요합니다.
- `push_force_n` 5 N, `contact_n` 3 N은 시작값입니다. 젠가가 모래에 박히면 줄이고, 접촉을 못 잡으면 `contact_n`을 올립니다.
- 0·2 mm 받침을 끼운 젠가를 5회씩 재서 캘리퍼스와 비교하고, 반복 오차가 2 mm 허용값보다 충분히 작은지 확인합니다.
