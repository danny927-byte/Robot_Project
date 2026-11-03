# 연결 설정

`ssh_config.example`은 실행 가능한 실제 서버 설정이 아니라 교체할 값이 표시된 예시다.
서버 정보는 현재 미정이다. `ssh_config.local`과 같은 로컬 복사본에 실제 값을 입력한다.

```bash
cp config/ssh_config.example config/ssh_config.local
```

파일을 편집한 뒤 Mac에서 `ssh -F config/ssh_config.local robot-server`로 연결한다.
VS Code 연결은 `docs/01-mac-remote.md`를 따른다.
