# hospital_sim

Gazebo Sim(Harmonic) 월드와 ROS 2 브리지. 현재는 단계 C-1 카메라 시험용 최소 월드만 있다. 로봇·병원 자산·Nav2는 없다.

## 구성

| 파일 | 내용 |
| --- | --- |
| `worlds/camera_test.sdf` | 바닥, 파란 상자(중심 x=2.0 m, 한 변 0.5 m), 고정 RGB-D 카메라(높이 0.5 m, +x 방향, 640x480, 10Hz, HFOV 1.047) |
| `worlds/camera_test_low.sdf` | 같은 장면, 카메라만 320x240 / 5Hz |
| `config/camera_test_bridge.yaml` | `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/clock`을 Gazebo → ROS 2로 전달 |
| `launch/camera_test.launch.py` | `LIBGL_ALWAYS_SOFTWARE=1`, `gz sim -s -r --headless-rendering` + `parameter_bridge` |
| `scripts/check_depth.py` | depth 1장의 encoding·단위와 영상 중심 깊이(기대값 1.75 m = 상자 앞면) 확인 |

## 실행 (서버)

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --packages-select hospital_sim && source install/setup.bash
ros2 launch hospital_sim camera_test.launch.py                         # 640x480 / 10Hz
ros2 launch hospital_sim camera_test.launch.py world:=camera_test_low.sdf   # 320x240 / 5Hz
ros2 launch hospital_sim camera_test.launch.py headless_rendering:=false    # 디스플레이가 있는 세션에서 GLX 사용
```

측정 일괄 실행: 저장소 루트에서 `bash scripts/measure_camera_test.sh [camera_test_low.sdf]`. 결과는 `data/runtime/camera_test/`(Git 제외)에 저장된다.

## 확인 포인트

- Gazebo rgbd_camera의 depth는 `32FC1`(float, m)로 브리지될 것으로 예상한다. 실측으로 확인할 것.
- 영상 중심 5x5 깊이 중앙값 ≈ 1.75 m. 위쪽(하늘)은 `inf`, 아래쪽은 바닥까지의 거리.
- frame_id는 `camera_link`로 설정했다. 광학 좌표계(`*_optical_frame`)와 TF는 아직 없다. 로봇을 넣을 때 정리한다.
