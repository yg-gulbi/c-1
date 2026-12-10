<div align="center">

# C-1 · 보도블록 포설·단차 검사

**Doosan M0609와 OnRobot RG2로 축소 모형 블록을 반복 배치하고, 작업자가 보정할 줄눈 위치를 확인합니다.**

![협동로봇이 공급대에서 블록 한 장을 집어 모형 차도 옆 보도에 놓는 3D 애니메이션](docs/images/paving-workcell.gif)

*작업 셀의 3D 애니메이션입니다. 1차 시연에서는 한쪽 보도에 블록 6장을 놓고 인접 줄눈 7곳의 높이 차를 검사합니다.*

![상태](https://img.shields.io/badge/status-Design-blue)

[시작](#시작) · [구성](#구성) · [역할](#역할) · [검증](#검증) · [참조](#참조) · [FAQ](#faq)

</div>

## 시작

저장소를 내려받고 Doosan·RG2 실행환경의 소스를 확인합니다.

```bash
git clone https://github.com/yg-gulbi/c-1.git
cd c-1
ls ws_dsr/src
```

[시스템 플로우차트](docs/parts/system/system-flowchart.md) · [요구사항과 시연 범위](docs/README.md) · [Doosan·RG2 실행 안내](docs/ws_dsr/README.md)

## 구성

개발 콘셉트와 마일스톤에 적힌 1차 시연 계획입니다. [개발 콘셉트](https://app.notion.com/p/432a62bb32db8087a40bd3d0fe3ad134)

```mermaid
sequenceDiagram
    participant O as 작업자
    participant R as M0609 · RG2
    participant T as 시공 트레이
    participant M as 단차 검사 및 기록
    O->>R: 블록 보충 및 작업 시작
    R->>T: 블록 6개를 2×3으로 배치
    R->>M: 인접 줄눈 7곳의 양쪽 높이 측정
    M-->>O: 줄눈 번호, 단차 및 판정 표시
```

## 역할

| 대상 | 역할 | 상태 |
| --- | --- | --- |
| [docker](docker/README.md) | C-1 컨테이너 설정 | 폴더 구성 |
| [docs](docs/README.md) | 요구사항, 설계, 시험 근거와 파트 기록 안내 | 정본 링크 및 기록 기준 |
| [frontend](frontend/README.md) | 작업자 화면 | 폴더 구성 |
| [backend](backend/README.md) | 서버 API와 데이터 처리 | 폴더 구성 |
| [ws_cobot1](ws_cobot1/README.md) | C-1 전용 ROS 2 패키지 | 워크스페이스 폴더 구성 |
| [ws_dsr](docs/ws_dsr/README.md) | Doosan·RG2 로봇 실행환경 | `ahnisinc/cobot_rg2` 커밋 `4d5657f` 원본 |

## 검증

| 시연 시험 | 현재 기준 | 상태 |
| --- | --- | --- |
| 정상 포설 | 3회 반복해 매회 블록 6개 배치와 줄눈 7곳 기록 | 계획 |
| 단차 계측 | 0·2·4 mm 시편을 각각 5회 측정하고 독립 계측값과 대조 | 계획 |
| 이상 단차 검출 | 모서리 블록에 단차를 만들어 인접 줄눈 2곳 표시 및 조정 후 재검사 | 계획 |
| 로봇 환경 | 연결된 로컬 환경에서 `m0609_rg2_bringup` 패키지 경로와 실행 인자 조회 | 확인 |

모형 단차 허용값은 계측 오차와 반복 범위를 확인한 뒤 정합니다. [기능 설계 및 검증 계획](https://app.notion.com/p/432a62bb32db8087a40bd3d0fe3ad134)

## 참조

| 자료 | 확인할 내용 |
| --- | --- |
| [BR](https://app.notion.com/p/432a62bb32db80959929da75a956c087) | 사용자 문제, 요구사항, 시연 범위 |
| [마일스톤](https://app.notion.com/p/432a62bb32db81bd83c4cfeefe6073a4?v=432a62bb32db817abc6b000c89c5d28d) | 단계별 일정과 완료 기준 |
| [개발 기록](docs/development-evidence.md) | 파트별 변경, 실행 로그, 시험 추적 원칙 |

## FAQ

<details>
<summary><b>다른 PC에서 ws_dsr는 어떻게 준비하나요?</b></summary>

저장소 루트의 `ws_dsr/`에서 원본 소스를 빌드합니다. `build/`, `install/`, `log/`는 각 PC에서 빌드할 때 생성됩니다. [Doosan·RG2 실행 안내](docs/ws_dsr/README.md)

</details>
