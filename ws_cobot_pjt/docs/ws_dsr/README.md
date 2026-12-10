<div align="center">

# ws_dsr · Doosan·RG2 로봇 실행환경

**`ahnisinc/cobot_rg2` 원본으로 M0609와 RG2의 브링업 환경을 구성합니다.**

![상태](https://img.shields.io/badge/status-ROS_2_Jazzy-blue)

[시작](#시작) · [구성](#구성) · [역할](#역할) · [검증](#검증) · [참조](#참조) · [FAQ](#faq)

</div>

## 시작

`ws_dsr/src/`에는 `ahnisinc/cobot_rg2`의 커밋 `4d5657f36a160eedb533ab1c975cd8a30c3e53b2`를 그대로 담았습니다. 기본 시스템 패키지, 그리퍼 드라이버와 가상 환경 의존성은 원본 안내를 따릅니다. [원본 커밋](https://github.com/ahnisinc/cobot_rg2/commit/4d5657f36a160eedb533ab1c975cd8a30c3e53b2) · [원본 설치 안내](../../ws_dsr/src/README.md)

Ubuntu 24.04와 ROS 2 Jazzy가 설치된 PC에서 Git 저장소 루트를 기준으로 실행합니다.

```bash
cd ws_cobot_pjt/ws_dsr
source /opt/ros/jazzy/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source install/setup.bash
```

같은 터미널에서 패키지 경로와 실행 인자를 조회합니다.

```bash
ros2 pkg prefix m0609_rg2_bringup
ros2 launch m0609_rg2_bringup bringup.launch.py --show-args
```

가상 환경을 실행할 때는 Docker와 DRCF 에뮬레이터 구성이 준비된 터미널에서 다음 명령을 사용합니다. 브링업이 시작되면 기존 `dsr01_emulator` 컨테이너를 정리하므로 이 컨테이너를 쓰는 실습 세션을 먼저 확인합니다.

```bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual
```

## 구성

| 경로 | 역할 |
| --- | --- |
| `ws_dsr/src/doosan-robot2/` | 두산 로봇 모델, 컨트롤러와 브링업 패키지 |
| `ws_dsr/src/onrobot-ros2/` | OnRobot 그리퍼 패키지 |
| `ws_dsr/src/rg2/m0609_rg2_bringup/` | M0609와 RG2 통합 브링업 |
| `ws_dsr/src/rokey/` | 원본 저장소에 포함된 예제 패키지 |

## 역할

| 대상 | 동작 | 조건 |
| --- | --- | --- |
| 가상 브링업 | DRCF 에뮬레이터, 로봇 제어와 가상 그리퍼 구동 | Docker 사용 가능 환경과 ROS 2 설치 |
| 패키지와 실행 인자 조회 | 설치 경로와 지원 인자 출력 | `ws_dsr/`에서 `install/setup.bash` 적용 |
| C-1 패키지 연동 | 기존 로봇 실행환경을 C-1의 하위 환경으로 사용 | [ws_cobot1](../../ws_cobot1/README.md)에서 프로젝트 기능 구현 |

## 검증

| 확인 항목 | 근거 |
| --- | --- |
| 소스 원본 대조 | 배포용 파일 1,464개의 내용과 실행 비트가 upstream 커밋과 일치 |
| 원본 패키지 탐색 | `colcon list`로 `m0609_rg2_bringup`과 원본 `rokey`를 포함한 패키지 35개 확인 |
| 이전 로컬 환경에서 환경 불러오기 | 2026-12-10 패키지 경로 조회와 `--show-args` 종료 코드 0 |
| 기존 가상 환경 | 2026-12-10 기존 로그에 14:16:04 KST 컨트롤러 활성화, TF 발행자 1개, 실행 중 관절값 변화 기록 |
| C-1 통합·실기 시험 | 계획 단계 |

## 참조

| 인자 | 동작 |
| --- | --- |
| `mode` | `virtual` 또는 `real`. 기본값은 `virtual` |
| `host` | 실제 로봇 모드의 컨트롤러 IP. 기본값은 `127.0.0.1` |
| `port` | 로봇 연결 포트. 기본값은 `12345` |

## FAQ

<details>
<summary><b>설치 스크립트 경로를 찾을 수 없으면 무엇을 확인하나요?</b></summary>

`ws_cobot_pjt/ws_dsr/`에서 원본 의존성을 설치하고 `colcon build --symlink-install`을 완료하면 `install/setup.bash`가 생성됩니다. [C-1 프로젝트 안내](../../README.md)

</details>
