<div align="center">

# Docker

**C-1 서비스에 필요한 컨테이너 빌드와 실행 설정을 관리하는 위치입니다.**

![상태](https://img.shields.io/badge/status-Scaffold-lightgrey)

[시작](#시작) · [구성](#구성) · [역할](#역할) · [검증](#검증) · [참조](#참조) · [FAQ](#faq)

</div>

## 시작

현재 C-1 전용 컨테이너 설정은 설계 단계입니다. 서비스의 실행 진입점과 의존성이 정해지면 해당 환경을 이 폴더에 정의합니다.

## 구성

| 경로 | 배치할 내용 |
| --- | --- |
| `docker/` | 이미지 빌드 정의, 서비스 구성, 환경 변수 사용 안내 |

## 역할

| 대상 | 용도 | 상태 |
| --- | --- | --- |
| C-1 서비스 | 실제 실행 진입점과 서비스 간 연결을 컨테이너 설정에 반영 | 구성 파일 작성 전 |
| Doosan 가상 환경 | 별도 로봇 실행환경에서 DRCF 에뮬레이터 사용 | [기존 실행 안내](../docs/ws_dsr/README.md) 확인 |

## 검증

C-1 Dockerfile과 Compose 구성은 작성 전입니다. 구현 후 이미지 빌드, 서비스 기동, 서비스 간 연결을 확인하고 실행 로그를 남깁니다.

## 참조

| 항목 | 확인할 곳 |
| --- | --- |
| 서비스 실행 진입점 | [Frontend](../frontend/README.md) · [Backend](../backend/README.md) |
| 로그 기록 기준 | [프로젝트 작업 규칙](../AGENTS.md) |

## FAQ

<details>
<summary><b>기존 Doosan 가상 모드는 어디에서 실행하나요?</b></summary>

별도 `ws_dsr/` 환경에서 ROS 2 브링업을 사용합니다. DRCF 에뮬레이터의 Docker 실행 조건은 해당 환경의 안내를 따릅니다. [Doosan·RG2 실행 안내](../docs/ws_dsr/README.md)

</details>
