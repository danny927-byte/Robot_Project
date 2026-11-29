# 2. GitHub와 Git 관리

원격 저장소의 기본 브랜치는 `main`이다. Mac에서 편집하고 Linux 서버에서 환경과 실행을 확인한다.

## 서버에서 작업 시작

서버 홈 경로에서 저장소를 복제한다. `~/Robot_Project`가 이미 있으면 먼저 내용을 확인한다.

```bash
git clone https://github.com/danny927-byte/Robot_Project.git Robot_Project
cd Robot_Project
bash scripts/check_linux_server.sh
```

## 평소 작업

main에는 재현 가능한 기준 상태를 두고, 기능별 브랜치에서 작은 단위로 커밋하고 GitHub에서 `main`을 대상으로 PR을 연다.

```bash
git switch -c feature/hospital-world
# 파일 수정 및 실행 확인
git status
git add .
git commit -m "feat: add waiting room world"
git push -u origin feature/hospital-world
```

가상환경·colcon 생성물·영상·실행 DB·다운로드 가중치는 제외한다. 실행용 지도 이미지와 재현용 가상 입력은 추적한다.
큰 메시/텍스처가 필요할 때 Git LFS 또는 버전이 고정된 다운로드 경로를 도입한다. 현재는 LFS 규칙을 설정하지 않았다.

- https://docs.github.com/en/get-started/git-basics/ignoring-files
- https://docs.github.com/en/repositories/working-with-files/managing-large-files/configuring-git-large-file-storage
