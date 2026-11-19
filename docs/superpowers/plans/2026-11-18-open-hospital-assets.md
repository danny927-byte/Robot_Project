# 공개 자산 기반 소형 병원 월드 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 상자·구로 만든 가구와 사람을 공개 3D 자산으로 교체하고, 소형 병원 배치·정적 지도·ROS launch에 연결한다.

**Architecture:** 기존 `hospital_layout.yaml`과 월드 생성기를 확장해 버전이 고정된 공개 자산을 배치한다. 별도 준비 스크립트가 원본과 해시를 검증하고 Ogre1용 정적 모델을 만든다. 실행 중에는 네트워크를 사용하지 않는다.

**Tech Stack:** Python 3 표준 라이브러리, PyYAML, OpenCV/NumPy(기존 생성기), SDF, ament_cmake, ROS 2 Jazzy, Gazebo Harmonic.

**Spec:** `docs/superpowers/specs/2026-11-18-open-hospital-assets-design.md` (승인된 원본: `codex/docs-open-hospital-assets`, `200242d`).

## 실행 기록 (2026-11-18)

사용자가 설계를 승인하고 추가 계획 질문 없이 코드 작성을 요청하여 직접 구현했다. 배송 브랜치에 main과 검증된 카메라 cleanup을 반영한 별도 `codex/open-hospital-assets`에서 작업했다. 자산 선정·준비 도구·월드/지도/설치 연결은 구현했고, 실제 다운로드/오프라인 재현과 로컬 검증을 수행했다. 서버 접근/ROS 실행은 수행하지 않았으므로 Task 4의 서버 검증은 미완료다. 로컬 검증·독립 리뷰 후 사용자의 명시적 요청으로 신규 소스 변경을 커밋하고 기능 브랜치에 push한다. 서버 실행 검증은 별도이며 main 병합은 하지 않는다.

## Global Constraints

- 대기실 하나·복도·약국 하나, 정지 인물 세 명이라는 실험 범위를 유지한다.
- 환자 세 명의 상·하의 조합(파랑/검정, 빨강/검정, 파랑/밝은 하의)을 유지한다.
- 서버에서 성공한 `LIBGL_ALWAYS_SOFTWARE=1`, Ogre1/GLX, 로그인된 `DISPLAY` 조건을 병원 launch에도 반영한다.
- 인지 노드는 모델 이름·정답 좌표를 후보 선택에 사용하지 않는다.
- 원본 URL, Git 커밋 또는 Fuel 버전, SHA-256, 제작자, 라이선스와 수정 내역을 기록한다.
- 원본 설치 스크립트를 실행하지 않는다. 큰 자산은 Git에서 제외한 캐시로 받으며 런타임 다운로드는 하지 않는다.
- 서버 검증 전에는 렌더링·사람 탐지·Nav2 성공을 주장하지 않는다.

## Review Focus

- 손상된 다운로드/변경된 원본: SHA-256 불일치 시 설치된 정상 자산을 보존하고 실패한다.
- 아카이브의 절대경로·상위경로·심볼릭 링크: 캐시 밖에 쓰지 않고 거부한다.
- 자산 캐시 없음/설치 경로 이동: launch가 누락 자산과 준비 명령을 알리고, 준비된 설치는 오프라인으로 해석된다.
- 외형과 충돌·지도 불일치: 가구 점유 범위와 실제 충돌을 동일한 배치 정보에서 만든다.
- 공개 인물의 크기·방향·재질 차이: 등록과 재탐색 시 전신·상하의가 보이고 원본 텍스처가 표시되어야 한다. 렌더링 검증은 서버에서 한다.

### Task 1: 구현 기반과 공개 자산 확정

**Files:** 승인 설계 문서, `assets/README.md`, 신규 `ros2_ws/src/hospital_sim/config/public_assets.json`, 신규 `ros2_ws/src/hospital_sim/licenses/`.

**Interfaces:** manifest의 `schema_version: 1`, 자산별 `id/source_url/revision/sha256/author/license/files/modifications`를 이후 준비 도구가 소비한다. `files`는 원본 상대경로와 프로젝트 내부 상대경로의 매핑이다.

- [ ] 원격 상태를 확인하고 승인 후 별도 작업 공간을 만든다. PR #2가 미병합이면 최신 배송 head에서 `codex/open-hospital-assets`로 분기하고 최신 main 및 필요한 카메라 수정 커밋을 반영한다. 충돌 시 서버에서 측정된 Ogre1/GLX 설정을 유지한다.
- [ ] 설계 커밋 `200242d`를 구현 브랜치에 반영하고 기존 core·배치 테스트의 기준 결과와 환경을 기록한다.
- [ ] AWS ros1 원본의 카운터·수납장·표지·커튼, Fuel의 의자·정적 사람을 조사한다. 사람 후보는 전신 가시성·상의/하의 수정 가능성·명시된 라이선스를 모두 충족해야 한다. 부적합하면 설계의 MakeHuman 기본 CC0 자산 경로를 사용한다.
- [ ] 채택 파일을 직접 내려받아 원본 LICENSE·NOTICE와 의존 파일을 조사하고, 움직이는 브랜치/`tip` 대신 커밋 또는 모델 버전을 고정한다. 크기·방향·재질 슬롯을 기록한다.
- [ ] 실제 다운로드 바이트에서 해시를 계산해 manifest를 작성한다. 별도 제작자 자산의 라이선스를 AWS 라이선스와 구분하고 출처 고지를 보관한다.
- [ ] manifest의 모든 필드와 의존 파일이 실제 원본에 대응하는지 검사하고 자산 선정 기록을 커밋한다.

### Task 2: 재현 가능한 자산 준비 도구

**Files:** 신규 `ros2_ws/src/hospital_sim/scripts/prepare_assets.py`, 신규 `ros2_ws/src/hospital_sim/test/test_public_assets.py`, `.gitignore`, `assets/README.md`.

**Interfaces:** `prepare_assets.py --cache PATH --output PATH [--offline]`. `prepare(manifest: dict, cache: Path, output: Path, offline: bool) -> None`; 완성된 출력은 `<output>/<asset_id>/model.config`, `model.sdf`, 메시·텍스처·고지를 포함한다. 출력 기본 경로는 `hospital_sim/models/public_assets/`, 캐시는 `assets/cache/`로 하고 둘 다 Git에서 제외한다.

- [ ] 임시 디렉터리·소형 로컬 fixture로 해시 불일치, 잘못된 경로/링크, offline 캐시 누락, 정상 캐시 재사용을 검증하는 테스트를 먼저 작성하고 실패를 확인한다.
- [ ] HTTPS 고정 URL과 해시를 검사하고 임시 디렉터리에 준비한 뒤 성공 시 출력에 반영한다. 아카이브 밖 파일 쓰기를 거부한다. 외부 원본 코드는 실행하지 않는다.
- [ ] 선정 자산에 필요한 모델 경로·단위·회전·Ogre1 재질 변환만 구현한다. 인물은 정적 메시와 충돌 형상으로 만들고 상하의 변형 세 개를 생성한다. 수정된 파일과 해시를 준비 보고서에 기록한다.
- [ ] `python3 -m unittest discover -s ros2_ws/src/hospital_sim/test -p test_public_assets.py -v`를 실행해 통과시킨다.
- [ ] 실제 manifest로 준비 후 `--offline`으로 재실행하고, 원본/변환 파일·고지가 모두 존재하는지 확인한다. 준비 절차를 문서화하고 커밋한다.

### Task 3: 월드·지도·패키지 설치 연결

**Files:** `hospital_sim/scripts/generate_world.py`, `config/hospital_layout.yaml`, `launch/hospital.launch.py`, `CMakeLists.txt`, `worlds/hospital_small.sdf`, `maps/hospital_small.{pgm,yaml}`, `test/test_layout.py`, `README.md`.

**Interfaces:** 기존 배치의 `people/furniture/locations`에 공개 자산 ID·배율·방향과 가구 점유 범위를 명시한다. 생성기는 외형을 공개 메시로, 충돌·점유 지도를 공통 배치 정보로 만든다. 기존 인지·미션 서비스 인터페이스를 유지한다.

- [ ] 월드가 공개 모델을 참조하며 기존 상자 마네킹이 사라지는지, 세 사람 색 조합과 이동 지점이 유지되는지 검사하는 실패 테스트를 추가한다.
- [ ] 가구 충돌 영역이 점유 지도에 포함되고 로봇 반경 0.22 m로 이름 있는 위치가 연결되는지 검사한다. 배치가 달라지면 월드·지도를 같이 재생성한다.
- [ ] 공개 모델 참조와 보수적인 충돌 형상을 생성기에 연결한다. 사람 모델의 이름은 시나리오 연출에서만 사용한다. 인지 코드에 정답 ID를 전달하지 않는다.
- [ ] CMake가 준비된 공개 모델을 share 경로에 설치하도록 하고, 누락 시 준비 명령을 포함한 오류를 낸다. launch는 설치 경로에서 리소스를 찾으며 Ogre1/GLX와 소프트웨어 렌더링을 사용한다.
- [ ] 임시 설치 트리로 복사해 개발 경로 없이 메시·텍스처 URI가 모두 해석되는지 검사한다. Python/XML/YAML 검사와 전체 관련 ROS 독립 테스트를 실행한다.
- [ ] 변경된 배치·지도와 설치/실행 안내를 함께 커밋한다.

### Task 4: 서버 검증과 최종 리뷰

**Files:** `docs/08-implementation-log.md`, `assets/README.md`, `hospital_sim/README.md` 및 발견된 결함의 해당 파일.

**Interfaces:** 서버 결과에는 환경·명령·원본 로그 경로·성공/실패/미실행을 기록한다. 로그와 녹화는 Git에서 제외한다.

- [ ] Mac에서 `bash scripts/check_local.sh`와 관련 정적 검사를 실행한다.
- [ ] 사용 가능한 서버 연결을 확인한 경우 서버에서 환경 점검, ROS source, `colcon build`/`colcon test`를 수행한다. 연결 정보가 없으면 그 사실을 명시하고 서버 의존 검증은 미완료로 둔다.
- [ ] 공개 가구 한 개·인물 한 명부터 RGB·Depth·LiDAR·충돌·텍스처를 관찰하고 이후 세 명으로 늘린다. 전신·상하의 ROI와 실제 person 검출을 확인한다.
- [ ] 설계의 35초 측정 기준(기본 9 Hz/RTF 0.9, 저부하 4.5 Hz/RTF 0.9)으로 장면 단독과 인지 포함을 구분해 측정한다. 인지 p95 0.5초는 초기 제안값으로 평가한다.
- [ ] 선행 배송 기능이 실행되면 지도 정합과 고정 목표 왕복을 확인한다. 자산 검증과 배송 통합 검증의 결과를 각각 기록한다.
- [ ] 최종 diff·고지·Git 제외 항목을 리뷰하고 남은 제약을 보고한다. PR과 병합은 실제 검증 상태에 맞춰 처리한다.
