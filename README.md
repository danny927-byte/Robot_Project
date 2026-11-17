# Robot_Project

대학병원 실내에서 환자의 의복 특징으로 대상을 다시 찾아 약을 배송하는 Gazebo 시뮬레이션 프로젝트.

## 현재 상태

- 완료: 프로젝트 기본 구조, Git 제외 규칙, VS Code 작업공간, 원격 개발 안내, 환경 점검 스크립트, GitHub 원격(origin) 연결.
- 구현(합성 단위 테스트만 통과): ROS 독립 의복 특징 추출·저장·비교 `ros2_ws/src/patient_perception/core` — [구현 기록](docs/08-implementation-log.md).
- 미정: Linux 서버 주소·계정·SSH 포트, 배포판·하드웨어 사양.
- 미실행: 서버 SSH 연결, ROS 2/Gazebo/Nav2 설치·기동, 카메라 렌더링 검증, `colcon build`.
- 작성(미실행): 소형 병원 월드·배송 로봇·Nav2 설정, 처방 QR → 가상 약국 → 재매칭 → 접근 → 가상 인계 ROS 노드와 launch. ROS 없이 core 단위 테스트만 통과 — [구현 기록](docs/08-implementation-log.md) 단계 D·E.
- 미확인: 서버 빌드·실행, YOLO 가중치와 마네킹 검출, Nav2 주행.

## 개발 환경의 역할

MacBook의 VS Code → Remote SSH → Linux 서버에서 편집·빌드·실행 → 서버에서 GitHub에 push.
Gazebo/RViz 화면은 서버의 원격 데스크톱으로 확인한다. 소스 코드는 서버 작업공간을 기준으로 관리한다.
GitHub는 변경 이력과 기기 간 전달에 사용하며, 실시간 폴더 동기화 도구로 사용하지 않는다.

## 순서대로 시작하기

1. Mac에서 `bash scripts/check_local.sh` 실행.
2. [Mac 연결 안내](docs/01-mac-remote.md)에 따라 SSH와 Remote SSH 구성.
3. [GitHub 관리 안내](docs/02-git-workflow.md)에 따라 저장소를 만들고 첫 push.
4. Linux 서버에서 저장소를 clone한 뒤 `bash scripts/check_linux_server.sh` 실행.
5. [Linux 환경 안내](docs/03-linux-server.md)에 따라 ROS/Gazebo 조합과 그래픽 경로 확정.
6. [개발 단계](docs/04-roadmap.md)에 따라 작은 월드부터 구현.

서버 정보가 미정이어도 로컬 문서와 코드 작성, Git 관리는 진행할 수 있다.

## 폴더

```text
Robot_Project/
├── config/                 # SSH 예시 등 공유 설정
├── docs/                   # 연결·설치·아키텍처·개발 순서
├── scripts/                # 설치하지 않고 환경을 확인하는 스크립트
├── ros2_ws/src/            # 향후 직접 개발할 ROS 2 패키지
├── assets/                 # 공유 자산 설명·출처 목록
├── data/examples/          # 재현용 가상 입력 데이터
└── Robot_Project.code-workspace
```

실제 Gazebo 월드·로봇·launch·Nav2 설정은 기능 구현 시 `ros2_ws/src`의 해당 ROS 패키지에 넣는다.
이 저장소는 원격 개발 준비 상태이며 로봇이 실행되는 완성 프로젝트는 아니다.

## 주요 문서

- [아키텍처](docs/architecture.md)
- [ROS 2 실전 강의 적용 지도](docs/05-ros2-lecture-notes.md)
- [개정 프로젝트 계획서](docs/06-project-proposal.md)
- [구현 인계서](docs/07-claude-code-handoff.md)
- [구현 기록](docs/08-implementation-log.md)
- [자산 출처 관리](assets/README.md)
