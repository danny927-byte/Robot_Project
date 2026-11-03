# 2. GitHub와 Git 관리

현재 단계에서는 로컬 Git 저장소를 준비한다. GitHub 원격 주소는 미정이며 저장소 생성·외부 업로드는 아직 수행하지 않았다.

## 첫 업로드: Mac에서 한 번

1. GitHub에서 `Robot_Project` 저장소를 생성한다. 공개 여부는 사용자가 선택한다. 로컬 파일을 올릴 것이므로 원격 README/License/gitignore 자동 생성은 선택하지 않는다.
2. 프로젝트 폴더에서 변경 내용을 확인한다.

```bash
git status
git diff
```

3. `git log -1`로 초기 커밋이 있는지 확인한다. 없다면 실제 사용할 Git 이름과 이메일을 설정한 뒤 커밋한다. 예시 값을 그대로 쓰지 않는다.

```bash
git config user.name "YOUR_NAME"
git config user.email "YOUR_GIT_EMAIL"
git add .
git commit -m "chore: initialize remote robotics workspace"
```

4. GitHub에서 복사한 실제 URL로 아래 값을 바꾼다. GitHub 인증과 집 Linux 서버 SSH 인증은 별개다.

```bash
git remote add origin YOUR_GITHUB_REPOSITORY_URL
git push -u origin main
```

이미 origin이 있으면 `git remote -v`로 먼저 확인하고 중복 등록하지 않는다.

## 서버에서 작업 시작

서버 홈 경로에서 실제 URL로 clone한다. `~/Robot_Project`가 이미 있으면 먼저 내용을 확인한다.

```bash
git clone YOUR_GITHUB_REPOSITORY_URL Robot_Project
cd Robot_Project
bash scripts/check_linux_server.sh
```

## 평소 작업

main에는 재현 가능한 기준 상태를 두고, 기능별 브랜치에서 작은 단위로 커밋한다.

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
