# ROS 2 소스 작업공간

예정 역할: simulation/description, bringup, perception, mission, pharmacy mock (`docs/07-claude-code-handoff.md` 3장).

| 패키지 | 상태 |
| --- | --- |
| `patient_perception` | ROS 독립 `core/`(의복 특징 추출·저장·비교)와 단위 테스트만 있음. ROS 노드·launch 없음. `colcon build`는 서버에서 아직 실행하지 않음 |
| `hospital_sim` | 단계 C-1 카메라 시험 월드(바닥·상자·고정 RGB-D 카메라, 로봇 없음)와 ros_gz_bridge launch. 서버에서 `colcon build`·실행·측정 완료(2026-11-18, `docs/08` 단계 C-1). `render_engine=ogre` + `DISPLAY=:0` 필요 |

나머지 패키지는 아직 없다. 서버 환경 확정 전에는 실행 가능한 ROS 패키지로 가장하지 않는다.
