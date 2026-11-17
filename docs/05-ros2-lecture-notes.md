# ROS 2 실전 강의의 프로젝트 적용 지도

출처: [핑크랩 R2R 실전편](https://www.youtube.com/watch?v=rNqT_xDLsbU) (2025-07-10). 영상 설명의 목차와 한국어 자동 생성 자막을 확인했다. 자막의 세부 명령어는 오인식 가능성이 있으므로 실제 구현 전에 공식 문서와 서버 환경에서 검증한다. 이 문서는 강의 내용을 복제한 자료가 아니라 이 프로젝트에 적용할 주제와 순서를 정리한 작업 메모다.

| 강의 구간 | 이 프로젝트에서의 쓰임 | 적용 시점 |
| --- | --- | --- |
| [29:38 ROS 2 Jazzy 설치](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=1778s) | 배포판 후보를 이해하는 참고 자료. 서버 배포판과 GPU·렌더링 경로 점검 전에는 버전을 확정하지 않는다. | 서버 점검 뒤 |
| [1:19:03 `cv_bridge`와 OpenCV](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=4743s), [1:39:29 파라미터](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=5969s) | Gazebo RGB 토픽을 받아 특징 추출 파이프라인을 구성하고 처리 크기·빈도를 파라미터화한다. | 작은 월드의 RGB/Depth 측정 뒤 |
| [2:07:27 HSV 처리](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=7647s) | 정지 인물 3명의 상의 색상과 상의·하의 조합 비교를 위한 초기 특징 후보. 조명 변화와 비슷한 옷에서 오인식률을 평가한다. | 특징 등록·비교 단계 |
| [3:18:58 TF2](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=11938s), [4:07:55 프레임 조회·RViz](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=14875s) | Depth 관측을 카메라 좌표계에서 이동 기준 좌표계로 변환한다. 관측 시각에 맞는 TF가 없으면 접근 목표를 만들지 않는다. | 접근 목표 단계 |
| [6:52:15 주행 상태 구분](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=24735s), [7:14:47 상태 머신](https://www.youtube.com/watch?v=rNqT_xDLsbU&t=26087s) | 재관찰·접근·인계·실패·취소 흐름의 참고 자료. Nav2와 근거리 제어의 모터 명령 제어권을 명확히 한다. | 배송 흐름 통합 단계 |

USB 카메라, ROS Domain Bridge, turtlesim PID, Qt 모니터, Raspberry Pi 실습은 현재 단일 로봇 Gazebo 시뮬레이션의 필수 구현 항목이 아니다. 강의의 OpenCV·TF2 예제만으로 환자 재식별이 완성되지는 않는다. 약국 왕복 후에는 `delivery_id`에 연결해 저장한 외형 특징으로 후보를 비교해야 하며, 추적 ID나 Gazebo 정답 ID를 사용하지 않는다.

강의 예제 코드를 그대로 가져오지 않는다. ROS 2 패키지와 실행 설정은 [로드맵](04-roadmap.md)의 측정 결과와 서버 환경이 정해진 뒤 `ros2_ws/src`에 프로젝트 용도로 작성한다.
