# Robot_Project

병원 안에서 로봇이 약을 받아 환자에게 전달하는 과정을 Gazebo로 실험하는 ROS 2 프로젝트입니다. 목표는 **약봉투를 확인하고, 목적지까지 이동하고, 환자를 다시 찾아 가상 인계하는 흐름**을 만드는 것입니다. 환자의 옷 특징은 사람을 다시 찾는 단서로 쓰며, QR이나 시뮬레이터의 정답 ID만으로 사람을 찾았다고 처리하지 않습니다.

병원 대기실 왕복 설계는 [계획서](docs/06-project-proposal.md)에 있습니다. 교수님 피드백 뒤에도 최종 시연은 이 **대기실 재탐색 시나리오**로 유지하기로 했습니다(방 ID 중심 시나리오는 채택하지 않음). 이 저장소는 실제 환자에게 약을 조제하거나 투약하는 시스템이 아닙니다.

## 프로젝트 요약

**무엇을 만들었나.** 병원 로비형 Gazebo 월드에서 로봇이 처방 QR을 읽고, 접수대에서 환자 옷차림을 등록한 뒤, 약국에서 약 봉투 QR을 대조하고, 대기실에서 그 환자를 다시 찾아 약을 가상으로 전달하고 출발점으로 돌아옵니다. ROS 2 Jazzy, Nav2, Gazebo Harmonic, GPU 없는 서버(소프트웨어 렌더링, CPU 추론)에서 동작합니다.

**시연 구성(12/8).** 시연 구성 리허설 5회 모두 배송 완료, 미션 185.0–186.6 s([구현 기록](docs/08-implementation-log.md) 2026-12-03).

| 단계 | 방법 |
|---|---|
| 처방·약 봉투 확인 | QR의 `delivery_id`로 처방, 환자 외형, 약 봉투를 연결 |
| 환자 재탐색 | YOLO26n 사람 검출 + 상·하의 HSV(유채색 밝기 3구간) 비교, `min_score` 0.76, 상·하의 모두 보여야 MATCH. 시뮬레이터 정답 ID는 쓰지 않음 |
| 이동 | Nav2 MPPI 제어기, 걷는 행인 2명과 서 있는 인물 4명이 있는 로비 |
| 복약 안내 | 인계 때 Gemini가 모의 처방전·진단서를 문장으로 풀고, 용량·횟수·기간이 약사 확인 값과 다르거나 API가 실패하면 문장 틀로 대체 |
| 로봇 화면 | QR 확인, 이동, 인계 단계마다 바뀌는 화면(`screen:=true`) |

**연구 결과 1: 행인이 있는 복도에서 RPP vs MPPI.** 행인이 로봇과 같은 지점에서 마주치도록 출발 시점을 고정하고 각 5회씩 돌렸습니다. 정면으로 마주 오는 행인에게는 MPPI가 덜 가까이 갔습니다(최소 틈 비교, Mann-Whitney p = 0.016). 하지만 두 제어기 모두 겹침이 있었고(RPP 5/5, MPPI 3/5), 가로지르는 행인을 더한 4명 장면에서는 차이가 사라졌습니다(MPPI 한 회차는 22 s 겹침). 여유 거리(inflation)를 0.9 m로 넓혀도 겹침은 줄지 않고 경로만 10 m 넘게 길어졌습니다. 서 있는 사람과의 틈은 +1–5 cm에서 +33–37 cm로 늘었습니다. 2D 라이다가 다리만 보고 사람의 움직임을 예측하지 않는 것이 한계로 보입니다.

![정면 행인과의 최소 틈](docs/figures/walkers_rpp_mppi_gap.png)

![행인 20 cm 안에 머문 시간](docs/figures/walkers_rpp_mppi_near.png)

그림은 `python3 scripts/sim/plot_controller_summary.py docs/figures`로 [구현 기록](docs/08-implementation-log.md)의 회차별 표에서 그렸습니다.

**연구 결과 2: 재식별에 VLM이 필요한가.** 같은 Gazebo 프레임에서 SmolVLM2-2.2B는 시험 128장 기준 정답 MATCH 16/40, 오인계 33으로, 유채색 밝기 3구간 HSV(20/40, 오인계 7)보다 정답이 적고 오인계가 많았습니다. 호출당 약 10 s(p50)가 걸려 시연 판정에서 뺐습니다. 새 방해 인물과 시점으로 만든 별도 확인 장면에서 HSV 3구간은 44/51, 오인계 0이었습니다(기록: [재식별 비교](https://github.com/danny927-byte/Robot_Project/blob/claude/project-thread-58ohc1/docs/08-implementation-log.md), `claude/project-thread-58ohc1` 브랜치, main 미병합).

**향후 과제.**
- 사람 움직임을 예측하는 제어: SFM-NMPC(Social Force + 비선형 MPC, IROS 2026, ROS 2 Humble용 Nav2 플러그인), 사람 궤적 예측을 MPPI 비용에 넣는 방법
- 사람 비용 지도: YOLO+Depth로 찾은 사람 위치를 Nav2 social costmap에 넣기
- 병원 내부에서 돌리는 소형 언어 모델(LoRA)로 복약 안내 대체: 환자 문서를 외부 API로 보내지 않기 위해
- 정면에서 구분이 어려우면 측면으로 옮겨 다시 보는 재관찰 장면([PR #48](https://github.com/danny927-byte/Robot_Project/pull/48), 미병합)

## 지금 어디까지 됐나요?

| 항목 | 현재 상태 |
| --- | --- |
| 의복 특징 비교 | 합성 데이터에서 상의 단독과 상·하의를 비교했고, Gazebo에서 외형 등록과 대기실 재매칭을 확인했습니다. |
| 카메라 시험 | Linux 서버에서 RGB-D 렌더링과 토픽 주기를 측정했고, Gazebo 영상에서 CPU 사람 검출을 확인했습니다. |
| 전체 배송 | 처방 QR → 가상 약국 → 봉투 대조 → 대기실 재매칭 → 접근 → 가상 인계 → 출발점 복귀가 서버에서 동작합니다. 작은 월드 RPP 10회 중 9회 성공(실패 1회는 늦게 켜진 Nav2에 바로 보낸 목표가 거부된 것으로, 이후 수정). 로비형 월드에서는 재확인 `no_position` 수정 뒤 16회(RPP 8, MPPI 8) 모두 출발점 복귀까지 성공했습니다. 봉투 불일치·대상 미발견·조제 시간 초과·진행 중 취소 뒤 복귀 실패 경로도 시연했습니다. |
| 행인 장면 제어기 비교 | 로비에 걷는 행인과 장식 인물을 넣고(`walkers:=true decor:=true`) 출발 시점을 고정(`walkers_start:=to_waiting_room`)해 RPP·MPPI 각 5회씩 비교했습니다. 행인 2명·4명, 여유 거리 확대(`nav2_extra:=nav2_wide_inflation.yaml`) 모두 배송은 5/5 성공했고, 결과는 위 "연구 결과 1"과 [구현 기록](docs/08-implementation-log.md)에 있습니다. |
| 복약 안내·로봇 화면 | 인계 때 모의 처방전·진단서를 LLM API(Gemini)로 읽어 복약 안내를 만들고, 약사 확인 값과 숫자가 다르면 문장 틀로 대신합니다(`llm:=true`, 기본은 문장 틀). 로봇 화면은 `screen:=true` 뒤 http://localhost:8090. |
| Nav2 제어기 비교 | RPP와 MPPI를 5바퀴씩 측정했습니다. 둘 다 15/15 도착, 바퀴당 108.2 s / 109.7 s이고 MPPI가 목표에 더 정확히 멈춥니다(위치 오차 약 0.05 m vs 0.10–0.14 m). MPPI가 목표 앞에서 멈추던 문제는 설정으로 고쳤습니다. DWB는 비교에서 제외했습니다. [실험 실행 순서](scripts/sim/README.md) |

피드백용 요약은 [진행 요약](docs/09-feedback-summary.md), 서버 측정값과 미확인 항목은 [구현 기록](docs/08-implementation-log.md)에 있습니다. 기록상 시험 서버는 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic이며, 카메라 렌더링에는 `LIBGL_ALWAYS_SOFTWARE=1`과 로그인된 서버 화면(`DISPLAY=:0`)을 사용했습니다.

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

이 명령은 **고정 카메라 시험 장면**을 실행합니다. 전체 배송 데모는 `ros2_ws`에서 `colcon build` 뒤 저장소 루트에서 `bash scripts/sim/run_delivery_demo.sh layout:=hospital_lobby_layout.yaml controller:=mppi`로 1회 실행하며, 결과는 `data/runtime/demo/<시각>/`에 남습니다. 시연(12/8)은 MPPI로 하며 `walkers:=true decor:=true llm:=true screen:=true`를 더합니다. 환자 재식별은 HSV 유채색 밝기 3구간(`chroma_val_bins: 3`), `min_score` 0.76, 상·하의 모두 필요(`min_common_parts: 2`)가 기본값입니다. 처음 측정(행인 출발 시점이 회차마다 다름)에서는 RPP가 5회 중 2회, MPPI가 0회 행인과 겹쳤지만, 마주치는 시점을 맞춘 재측정에서는 RPP 5/5, MPPI 3/5로 둘 다 겹쳤고 행인 4명 장면에서는 뚜렷한 차이가 없었습니다(docs/08). MPPI를 고른 이유는 회복 동작(spin)이 없었다는 점이며, 행인 회피 개선(SFM-NMPC, Collision Monitor)은 향후 과제입니다. launch 기본값은 기존 측정과 맞추기 위해 `rpp`로 둡니다. 카메라 주기와 깊이값을 다시 측정하려면 다른 터미널에서 ROS 환경을 설정한 뒤 저장소 루트에서 `bash scripts/measure_camera_test.sh`를 실행하세요. 측정 결과는 Git에서 제외된 `data/runtime/camera_test/`에 저장됩니다. 서버에 로그인된 그래픽 세션이 없다면 카메라 렌더링이 작동하지 않을 수 있습니다. 자세한 제약과 실행 설명은 [hospital_sim 안내](ros2_ws/src/hospital_sim/README.md)를 보세요.

Mac에서는 코드를 편집하고 Git을 관리하며, ROS 2·Gazebo 빌드와 실행은 Linux 서버에서 합니다. 연결 방법은 [Mac 원격 작업](docs/01-mac-remote.md), 브랜치와 PR 사용법은 [Git 작업 방식](docs/02-git-workflow.md)을 참고하세요.

## 폴더 안내

| 경로 | 내용 |
| --- | --- |
| `ros2_ws/src/patient_perception/` | 의복 특징 추출·비교 코어, 외형 등록·재매칭 노드 |
| `ros2_ws/src/hospital_sim/` | 고정 RGB-D 카메라 시험 월드, 소형 병원 월드·배송 로봇·브리지 |
| `ros2_ws/src/delivery_interfaces/`, `delivery_mission/`, `target_navigation/`, `hospital_bringup/` | 배송 메시지·서비스, 미션·가상 약국·QR 노드, 접근 목표, Nav2 설정·launch |
| `scripts/` | 로컬·서버 환경 확인 및 카메라 측정 |
| `data/examples/` | 실제 환자 정보가 아닌 가상 처방 예제 |
| `docs/` | 설계, 구현 순서, 서버 실측 기록 |
| `assets/` | 외부 자산 출처 기록 |

## 다음 작업

1. 재확인 `no_position` 수정(같은 프레임 RGB·깊이 짝, TF 수신 스레드)과 주행 목표 수락 시간 100 ms가 실패를 줄이는지 반복 실행으로 확인합니다. 수정 뒤 6회에서는 0건이지만 횟수가 적습니다([구현 기록](docs/08-implementation-log.md) 2026-11-27~28).
2. MPPI 전체 배송을 반복하고 제어 연산 시간을 측정합니다.
3. 교수님 피드백 반영: VLM·SAM 2는 오프라인 비교 결과로 정리(이 장면에서는 HSV 밝기 3구간으로 충분), 연구 중심은 행인 장면의 RPP vs MPPI 비교. 복약 안내 LLM과 로봇 화면은 구현했고 서버 확인 중입니다. 병원 내부 소형 모델(LoRA)로 바꾸는 것은 향후 계획입니다.

[아키텍처](docs/architecture.md) · [개발 로드맵](docs/04-roadmap.md) · [프로젝트 계획서](docs/06-project-proposal.md) · [Claude Code 인계서](docs/07-claude-code-handoff.md) · [구현 기록](docs/08-implementation-log.md)
