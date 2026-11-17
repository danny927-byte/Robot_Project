# Robot_Project

대학병원 실내에서 환자의 의복 특징으로 대상을 다시 찾아 약을 배송하는 Gazebo 시뮬레이션 프로젝트.

## 현재 상태

- 완료: 프로젝트 기본 구조, Git 제외 규칙, VS Code 작업공간, 원격 개발 안내, 환경 점검 스크립트, GitHub 원격(origin) 연결.
- 구현(합성 단위 테스트만 통과): ROS 독립 의복 특징 추출·저장·비교 `ros2_ws/src/patient_perception/core` — [구현 기록](docs/08-implementation-log.md).
- 서버 확인: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic에서 `hospital_sim`의 고정 RGB-D 카메라 시험 월드를 빌드·측정했다. [실측 기록](docs/08-implementation-log.md)을 참고한다.
- 미구현: 배송용 병원 월드·로봇 주행, 사람 탐지(YOLO) 연동, 약국 왕복·대상 접근 기능.

## 개발 환경의 역할

MacBook의 VS Code → Remote SSH → Linux 서버에서 편집·빌드·실행 → 서버에서 GitHub에 push.
Gazebo/RViz 화면은 서버의 원격 데스크톱으로 확인한다. 소스 코드는 서버 작업공간을 기준으로 관리한다.
GitHub는 변경 이력과 기기 간 전달에 사용하며, 실시간 폴더 동기화 도구로 사용하지 않는다.

## 개발 절차

1. Mac에서 `bash scripts/check_local.sh` 실행.
2. [Mac 연결 안내](docs/01-mac-remote.md)에 따라 SSH와 Remote SSH 구성.
3. [GitHub 관리 안내](docs/02-git-workflow.md)에 따라 기능 브랜치와 PR로 변경을 관리.
4. Linux 서버에서 `bash scripts/check_linux_server.sh`로 현재 환경을 재확인.
5. [Linux 환경 안내](docs/03-linux-server.md)와 [구현 기록](docs/08-implementation-log.md)을 확인.
6. [개발 단계](docs/04-roadmap.md)에 따라 카메라 시험 다음 단계를 구현.

서버에서 확인한 소프트웨어와 카메라 측정 결과는 구현 기록에 남겨 두었다.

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

고정 카메라 시험 월드와 launch는 `ros2_ws/src/hospital_sim`에 있다. 배송용 월드·로봇·Nav2 설정은 아직 구현되지 않았다.

## 주요 문서

- [아키텍처](docs/architecture.md)
- [ROS 2 실전 강의 적용 지도](docs/05-ros2-lecture-notes.md)
- [개정 프로젝트 계획서](docs/06-project-proposal.md)
- [구현 인계서](docs/07-claude-code-handoff.md)
- [구현 기록](docs/08-implementation-log.md)
- [자산 출처 관리](assets/README.md)
