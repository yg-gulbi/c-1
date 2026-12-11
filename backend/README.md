<div align="center">

# Backend

**로봇 작업 상태와 검사 결과를 작업자 화면에 전달하는 서버 코드를 개발하는 위치입니다.**

![상태](https://img.shields.io/badge/status-Scaffold-lightgrey)

[시작](#시작) · [구성](#구성) · [역할](#역할) · [검증](#검증) · [참조](#참조) · [FAQ](#faq)

</div>

## 시작

`app/`에 서버 코드를 배치합니다. FastAPI와 Flask는 후보이며, 프레임워크와 실행 모듈 이름은 팀 설계에서 확정합니다.

## 구성

| 경로 | 배치할 내용 |
| --- | --- |
| `app/` | API 진입점, 상태와 결과를 처리하는 코드, 로봇 연동 코드 |

## 역할

| 대상 | 전달할 정보 | 확정할 내용 |
| --- | --- | --- |
| 작업 상태 | 포설과 측정의 진행 상태, 예외 상태 | 상태 체계와 갱신 방식 |
| 검사 결과 | 줄눈 번호, 단차값, 판정 | 단위, 데이터 형식과 오류 응답 |
| ROS 2 연동 | C-1 기능 노드의 상태와 결과 수신 | 전달 방식과 인터페이스 책임 범위 |

## 현재 구현

| 파일 | 내용 |
| --- | --- |
| `app/main.py` | 관제 웹 백엔드 (ROS 2 노드 `/paving_web`, 읽기 전용). `/paving/status`를 받아 `/api/snapshot`, `/events`(SSE), `/api/results`(CSV·JSON), `/api/alarms`로 전달하고 `frontend/src` 화면을 서빙 |

```bash
cd ws_cobot1 && colcon build --packages-select paving_hmi && source install/setup.bash && cd ..
python3 backend/app/main.py                                   # http://<노트북 IP>:8000
python3 backend/app/main.py --ros-args -p port:=8077 -p host:=127.0.0.1
```

프레임워크 없이 Python 표준 라이브러리 HTTP 서버를 씁니다. 공통 형식은 `paving_hmi.protocol`을 가져다 씁니다. 자세한 내용은 [HMI 파트 기록](../docs/parts/hmi/README.md)에 있습니다.

## 검증

현재는 폴더 구성 단계입니다. 구현 후 API 요청·응답, ROS 2 상태 수신, 오류 전달을 계약에 맞춰 확인하고 통합시험 기록에 연결합니다.

## 참조

| 항목 | 위치 |
| --- | --- |
| 작업자 화면 | [Frontend](../frontend/README.md) |
| ROS 2 프로젝트 패키지 | [ws_cobot1](../ws_cobot1/README.md) |
| 인터페이스 변경 원칙 | [AGENTS.md](../AGENTS.md) |

## FAQ

<details>
<summary><b>서버의 실행 명령은 언제 추가하나요?</b></summary>

프레임워크와 실제 진입점을 확정하고 기동을 확인한 뒤, 해당 명령과 환경 설정을 이 문서에 기록합니다.

</details>
