# hospital_sim

Gazebo Sim(Harmonic) 월드와 ROS 2 브리지. 현재는 단계 C-1 카메라 시험용 최소 월드만 있다. 로봇·병원 자산·Nav2는 없다.

## 구성

| 파일 | 내용 |
| --- | --- |
| `worlds/camera_test.sdf` | 바닥, 파란 상자(중심 x=2.0 m, 한 변 0.5 m), 고정 RGB-D 카메라(높이 0.5 m, +x 방향, 640x480, 10Hz, HFOV 1.047) |
| `worlds/camera_test_low.sdf` | 같은 장면, 카메라만 320x240 / 5Hz |
| `config/camera_test_bridge.yaml` | `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/clock`을 Gazebo → ROS 2로 전달 |
| `launch/camera_test.launch.py` | `LIBGL_ALWAYS_SOFTWARE=1`, `gz sim -s -r`(기본 GLX, `headless_rendering:=true`면 EGL) + `parameter_bridge` |
| `scripts/check_depth.py` | depth 1장의 encoding·단위와 영상 중심 깊이(기대값 1.75 m = 상자 앞면) 확인 |

## 실행 (서버)

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --packages-select hospital_sim && source install/setup.bash
export DISPLAY=:0   # SSH에서 실행할 때: 서버 데스크톱 세션의 디스플레이로 렌더링
ros2 launch hospital_sim camera_test.launch.py                         # 640x480 / 10Hz
ros2 launch hospital_sim camera_test.launch.py world:=camera_test_low.sdf   # 320x240 / 5Hz
```

서버(G210/nouveau)에서는 다음 두 조합이 `gz sim`을 segfault시킨다(Mesa `driCreateNewScreen3`, 2026-11-18). 그래서 월드는 `render_engine=ogre`(Ogre1, GLX llvmpipe), launch 기본은 `headless_rendering:=false`다.

- `--headless-rendering`(EGL): `EGL_PLATFORM=surfaceless`, `MESA_LOADER_DRIVER_OVERRIDE=llvmpipe`로도 해결되지 않음
- `render_engine=ogre2`: `--headless-rendering` 없이도 OGRE-Next GL3Plus가 EGL 장치를 열다가 죽음

측정 일괄 실행: 저장소 루트에서 `bash scripts/measure_camera_test.sh [camera_test_low.sdf]`. 결과는 `data/runtime/camera_test/`(Git 제외)에 저장된다.

## 확인 포인트

- Gazebo rgbd_camera의 depth는 `32FC1`(float, m)로 브리지된다(2026-11-18 서버 실측).
- 영상 중심 5x5 깊이 중앙값 ≈ 1.75 m. 위쪽(하늘)은 `inf`, 아래쪽은 바닥까지의 거리.
- frame_id는 `camera_link`로 설정했다. 광학 좌표계(`*_optical_frame`)와 TF는 아직 없다. 로봇을 넣을 때 정리한다.
