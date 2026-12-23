# 실행 환경 재현

[명령 안내](../README.md) · [검증 기록](validation.md)

## Linux 또는 WSL PC

1. `git clone https://github.com/INHA-AIM/2026-SMH.git`으로 `main`을 받아 `cd 2026-SMH`로 이동한다. 실차 기록과 미커밋 자료까지 필요하면 별도 보관한 워크스페이스의 `restore/restore.py`로 새 경로에 복원한다.
2. Git, Bash, Python 3, Docker BuildKit이 필요하다. Windows에서는 Docker Desktop WSL 통합을 켜고 Linux 파일 시스템에 저장소를 둔다. 호스트에 ROS 설치는 필요 없다.
3. `./run.sh build`를 실행한다. Kit가 없으면 v1.0.0의 src만 가져와 커밋 `ba54c2ee161e48e629a60c9d158d4dceeaf6ad3c`과 비교한 뒤 팀 패치를 적용한다. 공유 링크나 다른 버전, 패치 충돌이 있으면 중단한다. 이때 기존 파일은 그대로 두고 새 작업 트리를 사용한다.
4. `./run.sh test`와 `./run.sh sim --headless --verify`로 먼저 확인한다. 특히 새 PC에서는 다른 환경에서 만든 build, install, log 디렉터리를 복사하지 않는다.
5. `data/bags/sessions.csv`와 각 세션 디렉터리가 있으면 `SMH_DATA=/경로/data ./run.sh replay out_cam --limit 100`을 실행한다. 경로를 직접 지정해도 된다.

[Dockerfile](../Dockerfile)은 Ubuntu 22.04 기반 ROS Humble 이미지 다이제스트와 numpy 1.26.4, onnxruntime 1.23.2를 고정한다. OpenCV, Gazebo Classic 및 ROS 패키지는 시스템 저장소에서 설치한다. APT와 하위 의존성 버전은 설치 시점에 따라 바뀔 수 있다. 빌드 시 네트워크 오류가 계속되면 `UBUNTU_MIRROR=https://archive.ubuntu.com/ubuntu ./run.sh build`로 대체 미러를 지정한다. 실행 이미지는 `smh-integration:humble`이다.

실행 컨테이너는 외부 네트워크 없이 동작한다. GUI는 X11 소켓과 소프트웨어 OpenGL, 헤드리스는 Xvfb를 사용한다. 초기 모델 로딩에 시간이 걸린다. 오프라인 GUI가 Fuel 서버를 조회할 때 경고가 남을 수 있다. 실제 실패 여부는 `--verify` 결과와 프로세스 종료 로그로 판단한다. GUI 인증이 안 되면 헤드리스로 먼저 확인한다. 과거 GPU Compose 도구는 보조 경로다.

## 보드 또는 다른 작업 트리

보드 기본 이미지는 ARM64 Ubuntu 22.04와 ROS 2 Humble이다. 장치와 패키지는 [보드 안내](board-workflow.md)를 따른다. PC와 보드 사이에 Git 소스만 옮긴다. Git worktree의 `.git` 파일은 원래 저장소를 가리키므로 폴더만 복사하면 Git 명령이 실패한다. `main`을 다른 PC로 옮길 때는 새 이름의 전체 번들을 만들 수 있다.

```bash
git bundle create ../smh-review.bundle main
git bundle verify ../smh-review.bundle
```

대상에서 전송 파일의 SHA-256을 원본과 대조한 뒤 새 경로에 복제한다.

```bash
git clone --branch main ./smh-review.bundle 2026-SMH-review
cd 2026-SMH-review
./run.sh build
./run.sh test
```

이 방식은 번들을 origin으로 등록한다. 보드에서 자동 pull은 사용하지 않는다. 커밋에 들어가지 않은 실험, 데이터와 복구본은 별도 보존한다. 워크스페이스의 `restore/integration.bundle`은 history.bundle이 필요한 증분 파일이라 위의 독립 번들과 용도가 다르다.
