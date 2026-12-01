# Robot_Project 작업 지침

이 저장소는 병원 내 약 배송 로봇의 Gazebo 시뮬레이션 프로젝트다. 환자 의복 특징 비교, Gazebo 카메라와 병원 월드, ROS 2 배송 흐름과 Nav2 연동을 다룬다. 기능별 구현·병합 상태는 현재 작업 브랜치와 `main`의 Git 기록 및 실제 파일로 확인하고, 서버 실행 결과와 미검증 항목은 `docs/08-implementation-log.md`의 해당 브랜치 기록과 대조한다.

## 작업 전 확인

- 프로젝트 현황과 시작 순서는 `README.md`를 읽는다.
- 기능 범위와 설계 결정은 `docs/architecture.md`, 구현 순서는 `docs/04-roadmap.md`를 따른다.
- Mac 연결과 Linux 서버 설정은 `docs/01-mac-remote.md`, `docs/03-linux-server.md`를 참고한다.
- 구현 순서·완료 기준은 `docs/07-claude-code-handoff.md`, 단계별 결과와 미확인 항목은 `docs/08-implementation-log.md`를 읽는다.
- 문서의 과거 상태 설명보다 실제 파일, Git 상태, 환경 점검 결과를 우선한다.

## 서버 환경

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15(Harmonic)를 확인했다.
- 터미널마다 `source /opt/ros/jazzy/setup.bash`를 먼저 실행한다.
- GPU가 GeForce G210(nouveau 드라이버)이라 하드웨어 가속을 쓸 수 없다. Gazebo 화면과 카메라 센서는 `LIBGL_ALWAYS_SOFTWARE=1`을 설정해야 동작한다. 소프트웨어 렌더링이므로 카메라 해상도·주기와 real-time factor를 작은 장면에서 먼저 측정한다.

## Git 작업

- 기능별 브랜치(예: `feat/...`, `docs/...`)에서 작업하고 PR로 병합한다.
- `main`에 직접 push하지 않는다.

## 구현 원칙

- 첫 버전은 로봇 1대, 대기실 1개, 약국 1개, 정지 환자 3명이다. 로비 월드는 선택적으로 걷는 행인 2명(`walkers:=true`)과 장식 인물 4명(`decor:=true`)을 더한다. VLM은 판정에 사용하지 않는다(오프라인 비교 결과만).
- 복약 안내의 용량·횟수·기간은 약사 확인 기록(`data/examples/records/`)에서만 가져온다. LLM은 모의 문서만 받아 문장으로 풀어 쓰고, 숫자가 기록과 다르면 문장 틀로 대신한다. 실제 환자 문서는 외부 API로 보내지 않는다.
- 처방 QR, 환자 외형, 약 봉투는 `delivery_id`로 연결한다.
- 약국 왕복 후 대상 재탐색에는 저장된 외형 특징을 사용한다. 단기 추적 ID나 시뮬레이터 정답 ID로 대체하지 않는다.
- Depth와 TF로 접근 목표를 계산하고, 관측의 시각과 좌표계를 확인한다. 후보가 불명확하거나 깊이가 유효하지 않으면 추가 관찰로 돌아간다.
- Nav2 이동과 근거리 접근이 동시에 모터 명령을 내리지 않도록 제어권을 관리한다.
- 서버의 ROS/Gazebo 조합과 고정 카메라 렌더링은 확인했다. 사람 탐지의 CPU 추론 성능과 전체 배송 장면 성능은 별도로 측정한다.

## 파일과 검증

- ROS 2 소스, 월드, launch, Nav2 설정은 구현 시 `ros2_ws/src`의 해당 패키지에 둔다.
- 비밀값, 로컬 SSH 설정, 참조 이미지, 실행 DB, 녹화, 빌드 결과, 다운로드 모델 가중치를 Git에 추가하지 않는다. `.gitignore`를 확인한다.
- Mac에서 `bash scripts/check_local.sh`, 서버에서 `bash scripts/check_linux_server.sh`로 환경을 점검한다. 점검 결과 없이 설치나 실행 성공을 주장하지 않는다.
- 기능을 추가하면 관련 빌드 또는 실행 검증 결과와 아직 확인하지 못한 환경 의존성을 보고한다.
