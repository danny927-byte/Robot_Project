# Robot_Project

병원 안에서 로봇이 약을 받아 환자에게 전달하는 과정을 Gazebo로 실험하는 ROS 2 프로젝트입니다. 목표는 **약봉투를 확인하고, 목적지까지 이동하고, 환자를 다시 찾아 가상 인계하는 흐름**을 만드는 것입니다. 환자의 옷 특징은 사람을 다시 찾는 단서로 쓰며, QR이나 시뮬레이터의 정답 ID만으로 사람을 찾았다고 처리하지 않습니다.

현재의 병원 대기실 왕복 설계는 [기존 계획서](docs/06-project-proposal.md)에 있습니다. 교수님 피드백에 따른 코로나 환자·방 ID 중심의 작은 시나리오는 아직 설계와 코드에 확정 반영되지 않았습니다. 이 저장소는 실제 환자에게 약을 조제하거나 투약하는 시스템이 아닙니다.

## 지금 어디까지 됐나요?

| 항목 | 현재 상태 |
| --- | --- |
| 의복 특징 비교 | `patient_perception/core`에 상·하의 색상 특징 추출·저장·비교 코드가 있습니다. 합성 영상 단위 테스트만 수행했으며 실제 Gazebo 인물 인식은 아직 검증하지 않았습니다. |
| 카메라 시험 | `hospital_sim`에 바닥·상자·고정 RGB-D 카메라 월드가 있습니다. Linux 서버에서 빌드, 영상·깊이 토픽, 깊이값과 주기를 측정했습니다. |
| 전체 배송 | `feature/delivery-flow`(PR #2)에 처방 QR → 가상 약국 → 대기실 재매칭 → 접근 → 가상 인계 ROS 노드·launch, 공개 병원·사람 모델을 쓴 소형 월드, Nav2 DWB 설정 코드가 **작성되어 있습니다.** ROS 없이 core 단위 테스트만 통과했으며, 서버 `colcon build`·Gazebo 실행·Nav2 주행·사람 검출은 **아직 검증하지 않았습니다.** |

서버 측정값과 미확인 항목은 [구현 기록](docs/08-implementation-log.md)에 있습니다. 기록상 시험 서버는 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic이며, 카메라 렌더링에는 `LIBGL_ALWAYS_SOFTWARE=1`과 로그인된 서버 화면(`DISPLAY=:0`)을 사용했습니다.

## 지금 서버에서 해볼 수 있는 것

저장소의 `main`을 서버에 받아둔 상태에서, 서버 터미널에서 실행합니다. 첫 실행에는 ROS 2·Gazebo·ros_gz 관련 패키지가 설치되어 있어야 합니다.

```bash
cd ~/Robot_Project
bash scripts/check_linux_server.sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select hospital_sim
source install/setup.bash
export DISPLAY=:0
ros2 launch hospital_sim camera_test.launch.py
```

이 명령은 **고정 카메라 시험 장면**을 실행합니다. 로봇 배송 데모 명령은 아닙니다. 카메라 주기와 깊이값을 다시 측정하려면 다른 터미널에서 ROS 환경을 설정한 뒤 저장소 루트에서 `bash scripts/measure_camera_test.sh`를 실행하세요. 측정 결과는 Git에서 제외된 `data/runtime/camera_test/`에 저장됩니다. 서버에 로그인된 그래픽 세션이 없다면 카메라 렌더링이 작동하지 않을 수 있습니다. 자세한 제약과 실행 설명은 [hospital_sim 안내](ros2_ws/src/hospital_sim/README.md)를 보세요.

Mac에서는 코드를 편집하고 Git을 관리하며, ROS 2·Gazebo 빌드와 실행은 Linux 서버에서 합니다. 연결 방법은 [Mac 원격 작업](docs/01-mac-remote.md), 브랜치와 PR 사용법은 [Git 작업 방식](docs/02-git-workflow.md)을 참고하세요.

## 폴더 안내

| 경로 | 내용 |
| --- | --- |
| `ros2_ws/src/patient_perception/` | 의복 특징 추출·비교 코어, 외형 등록·재매칭 노드 |
| `ros2_ws/src/hospital_sim/` | 고정 RGB-D 카메라 시험 월드, 소형 병원 월드·배송 로봇·브리지 |
| `ros2_ws/src/delivery_interfaces/`, `delivery_mission/`, `target_navigation/`, `hospital_bringup/` | 배송 메시지·서비스, 미션·가상 약국·QR 노드, 접근 목표, Nav2 설정·launch (서버 미검증) |
| `scripts/` | 로컬·서버 환경 확인 및 카메라 측정 |
| `data/examples/` | 실제 환자 정보가 아닌 가상 처방 예제 |
| `docs/` | 설계, 구현 순서, 서버 실측 기록 |
| `assets/` | 외부 자산 출처 기록 |

## 다음 작업

1. 교수님 피드백에 맞춰 첫 배송 시나리오의 범위를 확정하고 계획서·인계서를 갱신합니다.
2. 별도 배송 기능 브랜치의 코드를 리뷰한 뒤 서버에서 패키지 빌드와 작은 월드 실행을 확인합니다.
3. 환자 탐지·의복 재매칭·방 또는 약국 확인·가상 인계를 한 건의 배송으로 연결합니다.
4. 기본 데모가 동작하면 동일한 조건에서 Nav2 제어기 DWB와 MPPI를 비교합니다.

[아키텍처](docs/architecture.md) · [개발 로드맵](docs/04-roadmap.md) · [프로젝트 계획서](docs/06-project-proposal.md) · [Claude Code 인계서](docs/07-claude-code-handoff.md) · [구현 기록](docs/08-implementation-log.md)
