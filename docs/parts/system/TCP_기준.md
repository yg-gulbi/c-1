# C-1 로봇의 TCP 기준

C-1 로봇(M0609 + RG2) 코드의 TCP는 제어기에 등록된 **`GripperDA_v1`** 이다. 2026-12-11 사용자가 확인했다.

```python
set_tcp("GripperDA_v1")
```

- **사용하는 코드** — `ws_dsr/src/rokey/rokey/`의 `block_place*.py`, `move.py`, `simple_input.py`가 이 TCP를 쓴다. 이 파일들은 `TCP_NAME = "GripperDA_v1"`이나 `set_tcp("GripperDA_v1")`로 지정한다. chan의 `stock_probe.py`도 같은 TCP를 쓴다.
- **작업맵과의 관계** — 작업맵 좌표는 로봇 BASE 기준이다. 제어기에 이 TCP가 적용된 상태에서 TCP 목표를 지시하므로, 코드에서 그리퍼 길이 오프셋을 다시 더하지 않는다.
- **정정 내역** — 이 문서의 이전 판에는 "플랜지 기준 Z = +280 mm"라고 적혀 있었다. 이 값은 잘못 적힌 것이다(2026-12-11 사용자 확인). 280 mm를 근거로 Z를 보정하지 않는다.
- **혼선 기록** — 한때 펜던트에 `GripperDA_v228`(그리퍼 길이 약 215 mm)이 보여서 코드를 v228로 바꿨다가 v1으로 되돌렸다. 자세한 내용은 [`docs/parts/pick-place/troubleshooting.md`](../pick-place/troubleshooting.md)의 "6. TCP 이름 혼선"에 있다.
- **확인 범위** — `GripperDA_v1`에 등록된 X·Y·Z 오프셋과 회전각의 실제 숫자는 아직 문서로 옮기지 않았다. 펜던트의 TCP 설정 화면에서 확인해 이곳에 적는다.
