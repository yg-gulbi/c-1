# 단차 검사 노드 ↔ HMI 연동 (paving_inspect)

HMI 담당(조찬형)과 설치 담당(이준혁)에게 공유하는 문서입니다. 2026-12-12 기준, 브랜치 `ycs`.
토픽 이름은 `paving_inspect/topics.py`, 메시지 모양은 `paving_inspect/hmi_state.py`에 있습니다.

## 1. 개요
- 검사 노드는 재고 노드(`paving_stock/stock_probe.py`)와 같은 방식입니다. 공정 노드 없이 별도 노드로 떠 있고, HMI와 전용 토픽으로 직접 주고받습니다.
- 파라미터 `once`의 기본값은 false입니다. 노드를 켜면 홈 이동과 그리퍼 닫기를 한 뒤 요청을 기다립니다. 검사 중에 온 요청은 무시하고 로그만 남깁니다.
- 메시지는 모두 `std_msgs/String`에 JSON을 담습니다. 커스텀 msg는 없습니다.

```bash
sod
source ~/c-1/ws_cobot1/install/setup.bash
ros2 run paving_inspect inspect_node                       # 요청 대기 (HMI 연동)
ros2 run paving_inspect inspect_node --ros-args -p once:=true -p cells:="[9,10,11,12]"   # 혼자 한 번 실행 (터미널에서 선택)
```

손으로 시험할 때 쓰는 명령입니다.
```bash
ros2 topic pub --once /paving/inspect_request std_msgs/String "{data: '{\"cells\": [9, 10, 11, 12], \"tol\": 1.5}'}"
ros2 topic echo /paving/inspect_result
ros2 topic pub --once /paving/inspect_decision std_msgs/String "{data: '{\"id\": 1, \"cell\": 9, \"choice\": \"repress\"}'}"
```

## 2. 토픽

| 토픽 | 방향 | QoS | 내용 |
| --- | --- | --- | --- |
| `/paving/inspect_request` | HMI → 검사 | 기본 (depth 10) | 검사 요청 |
| `/paving/inspect_result` | 검사 → HMI | depth 1, **TRANSIENT_LOCAL** | 상태 전체. 칸 측정 시작·판정·질문·끝마다, 그리고 1초마다 다시 보냄 |
| `/paving/inspect_decision` | HMI → 검사 | 기본 | 작업자 답 |
| `/paving/install_result` | 설치 → 검사 | 기본 | 칸별 설치 결과. 예전 이름 `/paving/install/result`도 같이 받음 |

`/paving/inspect_result`는 재고 노드의 `/paving/stock_count`와 같은 규칙입니다. HMI 쪽 구독도 `TRANSIENT_LOCAL`로 해야 마지막 상태를 바로 받습니다.
HMI가 3초쯤 아무것도 받지 못하면 "검사 노드 없음"으로 보면 됩니다(재고의 `STOCK_LINK_TIMEOUT`과 같은 방식).

### 요청 `/paving/inspect_request`
```json
{"cells": [9, 10, 11, 12], "tol": 1.5}
```
- `cells`: 설치번호 목록입니다. 생략하거나 빈 목록이면 전체 12칸을 검사합니다.
- `tol`: 허용치(mm, 0 < tol ≤ 5)입니다. 생략하거나 범위를 벗어나면 yaml 값(1.5)을 씁니다.
- 빈 문자열이나 `{}`도 받으며, 이때는 전체 칸을 yaml 허용치로 검사합니다.

### 결과 `/paving/inspect_result`
아래 예시는 실제 코드(가짜 로봇, 9번 칸만 3 mm 높게 놓음)로 만든 값입니다.

질문 중(`deciding`):
```json
{"state": "deciding", "current": 8, "rows": 3, "cols": 4, "numbering": "ui",
 "dz": [null, null, null, null, null, null, null, null, null, null, null, null],
 "judge": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
 "status": [null, null, null, null, null, null, null, null, null, null, null, null],
 "reasons": [null, null, null, null, null, null, null, null, null, null, null, null],
 "tilt": [null, null, null, null, null, null, null, null, null, null, null, null],
 "ref_z": null, "tol": 1.5,
 "ask": {"id": 1, "cell": 9, "code": "STEP_FAIL",
         "msg": "9번 칸 단차 +2.25 mm (허용 ±1.5 mm, 평균 편차·이웃 칸 차이)",
         "actions": ["repress", "replace", "accept", "stop"], "value": 2.25, "limit": 1.5, "unit": "mm"},
 "summary": null, "csv": null, "cells": [9, 10, 11, 12], "seq": 1,
 "msg": "9번 칸 단차 +2.25 mm (허용 ±1.5 mm, 평균 편차·이웃 칸 차이)"}
```

끝(`done`, 9번은 작업자가 accept를 고름):
```json
{"state": "done", "current": -1, "rows": 3, "cols": 4, "numbering": "ui",
 "dz": [null, null, null, null, null, null, null, null, 2.25, -0.75, -0.75, -0.75],
 "judge": [0, 0, 0, 0, 0, 0, 0, 0, 3, 1, 1, 1],
 "status": [null, null, null, null, null, null, null, null, "STEP_FAIL", "PASS", "PASS", "PASS"],
 "reasons": [null, null, null, null, null, null, null, null, "step+neighbor", null, null, null],
 "tilt": [null, null, null, null, null, null, null, null, 0.0, 0.0, 0.0, 0.0],
 "ref_z": 120.75, "tol": 1.5, "ask": null,
 "summary": {"PASS": 3, "STEP_FAIL": 1, "MISSING": 0, "PROBE_TIMEOUT": 0, "INSERT_FAIL": 0, "inspected": 4,
             "ref_z_mm": 120.75, "max_abs_dev_mm": 2.25, "stopped": false, "stop_reason": null,
             "operator_actions": {"accept": 1}, "operator_action_cells": {"accept": [9]},
             "missing_install": 0, "max_sink_mm": 0.0, "repressed_cells": []},
 "csv": "/home/yuchan/c1_logs/inspect/inspect_20261212_160000.csv", "cells": [9, 10, 11, 12], "seq": 1,
 "msg": "검사 끝"}
```

### 작업자 답 `/paving/inspect_decision`
```json
{"id": 1, "cell": 9, "choice": "repress"}
```
- `id`와 `cell`이 지금 묻는 `ask`와 같고, `choice`가 `ask.actions` 안에 있을 때만 받습니다. 지난 질문의 답은 버립니다. `id`나 `cell`을 생략하면 지금 질문의 답으로 봅니다.
- 예전 형식 `/paving/cmd {"cmd": "inspect_decision", "cell_id", "alarm", "choice"}`도 아직 받지만 deprecated입니다(로그에 경고).

### 설치 결과 `/paving/install_result` (설치 담당 → 검사)
```json
{"cell_id": 3, "status": "PLACED"}
```
- `status`는 `PLACED`, `FAILED`, `SKIPPED` 중 하나입니다. `cell_id`는 **설치번호**(install_order 순서, 1부터)입니다.
- `FAILED`·`SKIPPED` 칸은 재지 않고 `MISSING`(미설치)으로 둡니다. 요청이 오기 전까지 받은 값을 씁니다.

## 3. 필드 설명

| 필드 | 뜻 |
| --- | --- |
| `state` | `idle`(요청 대기) / `measuring`(측정·판정 중) / `deciding`(작업자 답 대기) / `done`(끝) |
| `current` | 지금 재거나 묻는 칸의 **위치 인덱스**입니다. 없으면 -1 |
| `rows`, `cols` | 3, 4 (yaml `layout`) |
| `numbering` | `"ui"`: 칸 번호가 HMI `install_order`와 같다는 표시 |
| `dz` | 위치 인덱스 순서. 칸별로 평균 대비 최대 편차(mm, 부호 있음, + 높음)이고, 안 잰 칸은 null |
| `judge` | 위치 인덱스 순서. protocol `J_*` 숫자 (아래 표) |
| `status` | 위치 인덱스 순서. `PASS` / `STEP_FAIL` / `MISSING` / `PROBE_TIMEOUT` / `INSERT_FAIL` / null |
| `reasons` | 불합격 사유: `step`(평균 편차), `tilt`(기울기), `neighbor`(이웃 칸 차이)를 `+`로 묶음. `missing_after_place` 또는 메모 문구가 들어가기도 함 |
| `tilt` | 칸 안 두 측정점의 높이 차(mm) |
| `ref_z` | 기준 높이(측정점 평균, 로봇 베이스 Z mm) |
| `tol` | 이번 검사에 쓴 허용치 |
| `ask` | 작업자 질문 또는 null |
| `summary`, `csv` | 끝났을 때 요약과 CSV 경로 |
| `cells` | 이번에 검사하는 설치번호 목록 |
| `seq` | 요청마다 1씩 늘어남 |
| `msg` | 화면에 보일 짧은 문구 |

**위치 인덱스 = r × cols + c** (r = 0이 로봇에서 가장 먼 줄). HMI `protocol.install_order(rows, cols)`와 같은 규칙으로, **설치번호 k+1 = `install_order[k]` 위치**입니다.

rows 3, cols 4일 때 `install_order` = `[0, 1, 2, 3, 7, 6, 5, 4, 8, 9, 10, 11]`:

| 위치 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 설치번호 | 1 | 2 | 3 | 4 | 8 | 7 | 6 | 5 | 9 | 10 | 11 | 12 |

실물(위에서 봄): 먼 줄 Y≈175(레고 벽 쪽)는 1 2 3 4, 가운데 Y≈150은 8 7 6 5, 도로 쪽 Y≈124는 9 10 11 12입니다(각 줄에서 c = 0이 로봇 쪽).
검사는 도로 쪽 줄부터 9, 10, 11, 12, 5, 6, 7, 8, 1, 2, 3, 4 순서로 잽니다.

### judge 매핑 (protocol `J_*`)

| 검사 결과 | judge |
| --- | --- |
| 아직 판정 없음 | 0 `J_NONE` |
| `PASS` (두드려 넣기 뒤 합격 포함) | 1 `J_PASS` |
| `STEP_FAIL`, `INSERT_FAIL` | 2 `J_FAIL` |
| `STEP_FAIL`에서 작업자가 `accept` | 3 `J_ACCEPT` |
| `PROBE_TIMEOUT` (측정 실패, skip) | 4 `J_MEAS_FAIL` |
| `MISSING` (설치 실패·건너뜀이거나 측정상 블록 없음) | 5 `J_NOT_INST` |
| `MISSING`인데 설치 결과는 `PLACED` | 2 `J_FAIL` + reasons `missing_after_place` |

### ask와 actions

| code | 언제 | actions |
| --- | --- | --- |
| `STEP_FAIL` | 모든 칸을 잰 뒤 불합격 칸마다 | `repress`(두드려 넣고 다시 측정) / `replace`(빼고 다시 설치 요청, 상태 유지) / `accept`(작업자 승인) / `stop`(남은 질문 중단) |
| `PROBE_TIMEOUT` | 측정 중 한 점이 실패했을 때 바로 | `retry`(같은 점 다시) / `skip`(측정 실패로 둠) / `stop`(검사 중단) |

- `ask.value`는 그 칸의 편차(mm), `ask.limit`은 허용치, `ask.unit`은 `"mm"`입니다(PROBE_TIMEOUT은 value·limit·unit이 null).
- 답을 받으면 `ask`는 null이 되고 `state`는 `measuring`으로 돌아갑니다. 그 칸의 `judge`·`dz`는 **답을 반영한 뒤** 채워집니다.

## 4. 판정 규칙 요약 (inspect.yaml)
- **높이**: 손가락이 블록에 닿는 순간의 Z(힘 변화 3 N)를 씁니다. 칼라스톤 위에서는 누르면 0.2~1 mm 내려가서, 멈춘 뒤 Z보다 이 값이 안정적입니다.
- **기준**: 이번에 잰 칸들의 측정점 평균입니다. 그래서 판정은 **모든 칸을 잰 뒤**에 나오고, 그전에는 `dz`·`judge`가 null·0입니다. 4칸만 재면 평균이 높은 칸 쪽으로 쏠릴 수 있어, 최종 판정은 12칸 전체로 하는 것을 추천합니다.
- **허용치**: 평균 ±`tol`(기본 1.5 mm, 경계 포함). 넘으면 `step`.
- **기울기**: 칸 안 두 점 차이가 2.0 mm를 넘으면 `tilt`.
- **이웃**: 상하좌우 이웃 칸과 높이 차가 2.0 mm를 넘으면 `neighbor`. 두 칸 중 **평균에서 더 먼 칸**만 불합격입니다(같으면 높은 칸).
- **MISSING**: 기준보다 8 mm 넘게 낮으면 블록 없음으로 봅니다.
- **repress(두드려 넣기)**: 높은 쪽 측정점을 5번 톡톡 칩니다(150 mm/s, 위 10 mm ↔ 아래 4 mm). 한 타격에서 40 N을 넘으면 그 타격만 바로 들고 계속하고, 80 N을 넘으면 즉시 멈추고 `INSERT_FAIL`입니다. 라운드마다 다시 재서 합격하면 `PASS`, 최대 3라운드 뒤에도 불합격이면 `INSERT_FAIL`입니다.
- **낮은(꺼진) 칸은 repress하지 않습니다.** 메모 "꺼진 블록은 repress 불가 → replace 필요"를 남기고 상태는 그대로입니다.

## 5. HMI·설치 쪽에 요청·합의할 것
- [ ] `protocol.py`에 `INSPECT_REQ_TOPIC`, `INSPECT_TOPIC`, `INSPECT_DECISION_TOPIC`, `INSTALL_TOPIC` 상수 추가 (이름은 위 표, `topics.py`와 같게)
- [ ] "단차 검사" 버튼으로 요청 발행, 결과 맵 표시 (재고처럼 공정 노드 없이도 동작)
- [ ] `ask`가 오면 알람 패널에 `msg`와 `actions` 버튼 표시, 누르면 `/paving/inspect_decision` 발행 (`id`, `cell` 같이)
- [ ] `ACTIONS["repress"]` 버튼 글자: 지금 "다시 눌러 넣기" → "두드려 넣기"로 바꿀지
- [ ] 허용치: 계획의 `tol`을 요청 `tol`로 보낼지, yaml(1.5) 값을 쓸지
- [ ] `reasons`(step/tilt/neighbor/missing_after_place) 표시 방법
- [ ] 판정은 모든 칸을 잰 뒤 나오므로, 그전에는 `dz`가 null이라는 점 (측정 중에는 `current`로 진행만 표시)
- [ ] replace 뒤 다시 검사할 때 그 칸만 요청하면 평균이 그 칸만으로 잡힘 → 재검사는 이웃 칸까지 같이 요청하거나 전체로 할지
- [ ] calibrate(기준 높이 측정)도 요청 토픽으로 받을지 (지금은 `mode:=calibrate`로 따로 실행)
- [ ] upper/lower 인도와 Y 방향: 지금 검사 영역은 한 인도(3×4)뿐. HMI의 r=0(먼 줄)이 실물 Y≈175 줄과 맞는지 화면에서 확인
- [ ] `area: both`(24칸) 지원 시점
- [ ] 설치 담당(이준혁): `/paving/install_result`의 `cell_id`를 `install_order` 설치번호(1부터)로 보낼 것
