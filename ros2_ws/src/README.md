# ROS 2 소스 작업공간

**상태: 모든 ROS 노드·launch·Nav2 설정은 작성만 했고 서버에서 `colcon build`·실행한 적이 없다.** 검증된 것은 ROS 없이 돌린 core 단위 테스트와 정적 검사뿐이다(`docs/08-implementation-log.md` 단계 D·E).

| 패키지 | 종류 | 내용 | 검증 |
| --- | --- | --- | --- |
| `delivery_interfaces` | ament_cmake (rosidl) | `TargetObservation`, `DeliveryStatus` msg / `ScanQr`, `RequestPreparation`, `GetPreparationStatus`, `VerifyBag`, `CancelPreparation`, `RegisterAppearance`, `FindTarget`, `PlanApproach`, `Handover` srv | 미빌드 |
| `patient_perception` | ament_python | core: 의복 특징·매칭, YOLO ONNX 전후처리. 노드: `appearance_node` (등록·재매칭·RGB-D→TF 위치) | core 28 tests, 노드 미실행 |
| `target_navigation` | ament_python | core: depth 단위·역투영·정차 목표(footprint·선시 검사). 노드: `approach_planner_node` | core 12 tests, 노드 미실행 |
| `delivery_mission` | ament_python | core: 처방/봉투 QR, SQLite 배송 DB, 가상 약국, 상태 머신. 노드: `qr_scanner_node`, `pharmacy_node`, `mission_node` | core 21 tests, 노드 미실행 |
| `hospital_sim` | ament_cmake | 카메라 시험 월드(C-1), 소형 병원 월드·지도·QR 텍스처(`scripts/generate_world.py`로 생성), `turtlebot4`(기본)·`delivery_bot` 모델, 브리지, `scenario_node` | 배치 5 tests, Gazebo 미실행 |
| `hospital_bringup` | ament_cmake | Nav2 DWB 설정, `nav2.launch.py`, 전체 `delivery_demo.launch.py` | 미실행 |

## 노드 연결

```text
/camera/image ──► qr_scanner_node ── /delivery/scan_qr ─────────────┐
/camera/image,depth,info ─► appearance_node ── /perception/register_appearance, /perception/find_target ─┤
/global_costmap/costmap + TF ─► approach_planner_node ── /target/plan_approach ──┤
pharmacy_node ── /pharmacy/{request_preparation,get_status,verify_bag,cancel} ───┤
                                                                                 ▼
                     mission_node (core.mission 상태 머신) ── navigate_to_pose (Nav2, 유일한 이동 명령자)
                          │  /delivery/start, /delivery/cancel (std_srvs/Trigger)
                          └► /delivery/status ─► scenario_node (시뮬레이션 쪽: patient_a를 대기실로 이동)
```

## 서버에서 빌드·실행 (미검증 절차)

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-tf2-geometry-msgs
cd ros2_ws && colcon build --symlink-install && source install/setup.bash && cd ..
ros2 launch hospital_bringup delivery_demo.launch.py model_path:=$PWD/weights/yolo26n.onnx
ros2 service call /delivery/start std_srvs/srv/Trigger
```

YOLO 가중치는 Git에 없다. `weights/`에 ONNX로 내보내 두고 출처·버전을 `docs/08`에 기록한다. 가중치가 없으면 `appearance_node`는 `no_detector`로 응답하고 미션은 등록 실패로 끝난다(가짜 박스를 만들지 않음).

## ROS 없이 검증

```bash
for p in patient_perception delivery_mission target_navigation hospital_sim; do (cd ros2_ws/src/$p && python3 -m unittest discover -s test); done
python3 ros2_ws/src/hospital_sim/scripts/generate_world.py   # 배치 수정 후 월드·지도·QR 재생성
```
