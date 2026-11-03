# 자산 관리

초기 구성에서는 외부 월드·메시·사람 모델을 다운로드하지 않았다.
각 자산을 가져올 때 출처 URL, 버전/커밋, 라이선스, 수정 내용을 기록하고 LICENSE/저작권 고지를 보존한다.
큰 파일을 넣기 전에 Git LFS 또는 다운로드 스크립트 사용 여부를 정한다.

참고 후보:
- 병원 자산(보관된 ROS 1 코드): https://github.com/aws-robotics/aws-robomaker-hospital-world/tree/ros1
- Gazebo Harmonic Actor: https://gazebosim.org/docs/harmonic/actors/
- TurtleBot3: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/jazzy

첫 월드는 가벼운 바닥·벽·의자·카운터부터 만들고 카메라에서 인물이 검출되는지 우선 확인한다.
