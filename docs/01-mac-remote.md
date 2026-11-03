# 1. Mac에서 원격 개발 준비

## 현재 확인된 도구

초기 구성 시 Mac에 Git, SSH, Python 3, VS Code CLI가 존재했다.
Remote SSH 확장 설치 여부와 서버 접속은 아직 검증하지 않았다.

## 진행 순서

1. 프로젝트 루트에서 `bash scripts/check_local.sh`로 로컬 도구 확인.
2. 서버 접속 정보 확보: SSH 주소/별칭, 사용자명, 포트. 외부에서 접속한다면 기존 VPN 또는 사용 중인 원격 접속 경로도 확인한다.
3. `config/ssh_config.example`을 `config/ssh_config.local`로 복사하고 실제 값을 입력.
4. `ssh -F config/ssh_config.local robot-server` 실행. 첫 연결의 호스트 키는 서버 측 정보와 확인한 뒤 진행.
5. Mac VS Code에서 **Remote - SSH** 확장(`ms-vscode-remote.remote-ssh`) 설치.
6. VS Code의 사용자 설정에서 **Remote.SSH: Config File**을 로컬 파일의 절대경로로 지정한다. 현재 Mac 기준 `/Users/zaeyong/Desktop/Robot_Project/config/ssh_config.local`.
7. 명령 팔레트에서 **Remote-SSH: Connect to Host... → robot-server** 선택.
8. 원격 창에서 서버에 clone한 `~/Robot_Project` 폴더를 연다. 서버의 기존 폴더가 있다면 덮어쓰지 말고 내용을 먼저 확인한다.

Linux 서버 파일을 직접 편집하고 원격 터미널에서 실행한다. Mac과 서버에서 동시에 같은 브랜치를 수정하지 않는다. 기기를 바꿀 때 commit/push와 pull로 넘긴다.

## Gazebo/RViz 화면

Remote SSH는 GUI 원격 데스크톱을 제공하지 않는다. 서버의 데스크톱/디스플레이 서버와 그래픽 드라이버를 확인한 뒤 RDP/VNC 등 이미 사용 가능한 원격 데스크톱 방식을 정한다.
서버가 CLI 전용이면 이 단계를 따로 구성해야 한다. X11 forwarding을 기본 방식으로 가정하지 않는다.

## 공식 문서

- https://code.visualstudio.com/docs/remote/ssh
