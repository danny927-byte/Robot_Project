# 3. Linux 서버 점검 및 설치 순서

서버 주소·배포판·사양이 미정이므로 이 문서는 설치 안내다. 실제 서버 설치를 완료했다는 뜻이 아니다.
설치 스크립트로 임의의 OS를 변경하지 않으며, 아래 순서로 상태를 확인한 후 버전을 확정한다.

## 1. 사양 확인

서버에서 프로젝트를 clone한 뒤 실행한다.

```bash
bash scripts/check_linux_server.sh
```

출력에서 배포판/버전, CPU 아키텍처·코어, RAM, 그래픽 장치, DISPLAY/Wayland 유무, ROS/Gazebo 명령 존재 여부를 확인한다.
이 스크립트는 정보만 출력하며 패키지 설치나 sudo를 실행하지 않는다. 명령이 존재하는 것만으로 ROS와 카메라 렌더링이 작동한다고 판단하지 않는다.

## 2. 버전 선택

| 확인된 OS | 이 프로젝트의 설치 후보 |
|---|---|
| Ubuntu 24.04 | ROS 2 Jazzy + Gazebo Harmonic |
| Ubuntu 22.04 | ROS 2 Humble + Gazebo Fortress |
| 다른 배포판/버전 | 지원 조합을 재확인한 뒤 결정 |

두 조합 중 어떤 것도 아직 서버에 선택·설치하지 않았다. 기존 ROS가 있다면 먼저 보존하고 요구되는 튜토리얼과 모델의 호환성을 확인한다.

## 3. 기반 프로그램

배포판 확인 후 공식 절차로 Git·Python·SSH 서버, ROS 2, ros_gz, colcon, rosdep을 준비한다.
Ubuntu의 ROS apt 저장소 구성이 끝났고 선택한 ROS 배포판이 설치된 경우에만, 실제 배포판 이름으로 `ROS_DISTRO`가 설정된 터미널에서 다음 패키지를 검토한다.

```bash
sudo apt update
sudo apt install "ros-${ROS_DISTRO}-ros-gz" "ros-${ROS_DISTRO}-navigation2" "ros-${ROS_DISTRO}-nav2-bringup" python3-colcon-common-extensions python3-rosdep
```

위 명령은 ROS 기본 설치·apt 저장소 등록을 대신하지 않는다. rosdep 초기화가 되어 있지 않은 경우 공식 절차에 따라 한 번 구성한다. 사용자 shell 시작 파일을 자동 수정하지 않는다.

- Jazzy: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
- Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
- ROS/Gazebo 조합: https://gazebosim.org/docs/harmonic/ros_installation/

## 4. 화면·센서부터 확인

1. 원격 데스크톱으로 빈 Gazebo 월드를 표시한다.
2. 작은 RGB 카메라 장면을 실행하고 영상 메시지가 실제 나오는지 확인한다.
3. Depth 영상과 CameraInfo, TF 연결을 확인한다.
4. 그 뒤 사람 모델 1개와 CPU 탐지를 연결한다.

GPU가 없다는 조건은 외장 GPU가 없다는 뜻일 수 있다. 내장 그래픽이나 소프트웨어 렌더링 가능 여부는 드라이버와 환경에 따라 다르다.
Headless는 GUI 창을 생략하는 방식이며 카메라 렌더링 비용을 없애지 않는다. EGL/OGRE2 및 센서 출력을 따로 검증한다.
https://gazebosim.org/api/gazebo/6/headless_rendering.html

## 5. ROS 패키지가 추가된 뒤 빌드

현재 `ros2_ws/src`는 비어 있어 아직 빌드할 애플리케이션이 없다. 패키지를 작성한 뒤 선택한 ROS setup.bash를 source하고 아래를 실행한다.

```bash
cd ~/Robot_Project/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

모든 노드의 use_sim_time을 일치시키고 /clock·TF를 확인한다. 현재 실행 가능한 launch 파일은 제공하지 않는다.
