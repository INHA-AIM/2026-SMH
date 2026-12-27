# SEA:ME 2026 · D-Racer

ROS 2 Humble 기반의 D-Racer와 Gazebo Classic용 주행 코드다. PC에서는 Docker로 시뮬레이션과 실차 기록 분석을 하고, TOPST D3-G에서는 네이티브 환경으로 실행한다. 개발 기준은 `main`이다. 통합 전 브랜치는 `archive/2026-seame/<기존 브랜치명>` 태그로 확인할 수 있다. 대회 당시 설정과 결과는 [문서 목차](docs/README.md)에 남아 있다.

[설치와 새 PC 복구](docs/setup.md) · [IN 전 구간과 연산 성능](docs/course-validation.md) · [IN 진입 시험](docs/entry-validation.md) · [회전교차로 검증](docs/roundabout-validation.md) · [통합 검증 이력](docs/validation.md) · [보드 점검](docs/board-workflow.md) · [역할 분담](docs/roles.md) · [협업](docs/collaboration.md)

## PC에서 실행

Linux 또는 WSL에서 Git, Python 3, Docker BuildKit을 준비하고 이 저장소의 루트에서 실행한다. 처음 빌드할 때는 이미지와 패키지를 받을 네트워크가 필요하다. GUI에는 X11 또는 WSLg가 필요하다.

```bash
./run.sh build
./run.sh test
./run.sh sim --headless --verify
./run.sh sim
```

기본 코스는 IN이다. GUI 종료는 실행 터미널에서 Ctrl+C를 누른다. `--verify`는 자동으로 종료한다. 모델과 트랙은 저장소에 있으며, 시뮬레이션에 bag이나 보드가 필요하지 않다.

```bash
./run.sh sim route_mode:=out
./run.sh sim --verify
./run.sh sim --headless --verify --seconds 30 route_mode:=out
./run.sh sim --headless spawn_pose:=out_fork route_mode:=out
```

`--seconds`는 첫 전진 명령 이후 관찰할 최소 시뮬레이션 시간이다. 검증 기준은 카메라 영상과 유효한 플래너 경로, 전진 제어와 속도 명령, 출발점에서 1m 초과 이동, 단일 제어 발행자다. [출발 위치 목록](src/dracer_sim/config/spawn_poses.yaml)에서 다른 지점을 선택할 수 있다.

### 첫 IN·OUT 분기 검사

```bash
./run.sh sim --headless --verify-route --seconds 45 route_mode:=in
./run.sh sim --headless --verify-route --seconds 30 route_mode:=in spawn_pose:=inout_fork
./run.sh sim --headless --verify-route --seconds 45 route_mode:=out
```

`--verify-route`는 첫 전진 후 지정한 시뮬레이션 시간 안에 두 기준선을 올바른 방향과 순서로 통과하면 종료한다. 기본 제한은 45초다. 출발 위치는 `start`와 `inout_fork`를 지원한다. 다른 경로 진입, 시간 초과, 노드 오류와 종료 실패는 비정상 종료 코드로 알린다. 마지막 기준선은 IN의 `in_roundabout_entry` 출발 위치와 같은 높이다. 원형 차로에 합류하기 전 시험이 끝난다.

`runs/sim/<실행별 폴더>/`의 `trajectory.png`에서 파란 궤적과 초록색 목표선, 빨간색 반대 코스 기준선을 확인한다. `trajectory.csv`에는 위치와 최근 명령, `summary.json`에는 상태 전환, 통과 오차와 종료 결과가 있다. `--seconds 45` 다음에 `--capture`를 붙이면 카메라 JPEG도 시뮬레이션 시간 기준 0.2초 이상 간격으로 저장한다. 지도와 위치 정보는 판정기만 사용한다.

자동 검증은 결과를 수집한 뒤 격리된 Gazebo 서버에 종료를 요청한다. 서버가 종료되면 ROS 노드를 정리한다. `route_ok`는 기준선 통과, `server_stop_ok`는 종료 요청과 대기 완료, `shutdown_ok`는 자식 프로세스를 포함한 정상 종료 여부다. 전체 성공 여부는 `passed`와 명령 종료 코드로 확인한다.

### IN 회전교차로 한 바퀴와 출구 검사

```bash
./run.sh sim --headless --verify-roundabout
./run.sh sim --headless --verify-roundabout --capture spawn_pose:=in_roundabout_entry
./run.sh sim --headless --verify-roundabout --lateral-cm 5 --heading-deg -5 spawn_pose:=inout_fork
```

기본 `start`에서 출발하면 첫 IN 분기, 원형 차로 진입, 시계 방향 한 바퀴 이상, 출구 세 지점을 첫 전진 후 150초 안에 확인한다. `--seconds`로 제한을 바꾼다. 출구 마지막 지점은 흰색 도로로 합류하기 전이다. 시작 오차는 진행 방향 기준 왼쪽이 양의 cm, 반시계가 양의 도다. [회전교차로 검증 기록](docs/roundabout-validation.md)에 기준 좌표와 반복 시험 결과가 있다.

통과 판정은 차량 기준점에 적용한다. LIMO 차체 충돌 상자는 첫 바퀴에서 이론상 차로 경계를 넘은 구간이 있었다. 통합 저장소에서 `python3 -m tools.roundabout_clearance "$sim_run_dir"`로 첫 바퀴를 마친 실행 폴더의 여유 폭을 확인한다. Python 3과 PyYAML이 필요하다. 음수는 경계 초과를 뜻한다.

### IN 출발부터 결승 격자 복귀까지

```bash
./run.sh sim --headless --verify-course
./run.sh sim --headless --verify-course --capture --lateral-cm 5 --heading-deg -5
./run.sh sim --verify-course
```

`--verify-course`는 IN의 `start`에서 출발한다. 첫 분기와 회전교차로를 거쳐 흰색 차로에 합류하고, 동쪽 구간을 돌아 두 뒷바퀴 중심이 결승선을 통과해야 한다. 기본 제한은 시뮬레이션 시간 240초다. 마지막 명령은 GUI로 같은 판정을 실행한다.

`summary.json`의 `passed`는 경로·제어·정상 종료를 종합한 결과다. 복귀 구간 다섯 곳의 정밀도는 `quality_ok`와 `zones`에서 따로 확인한다. 차체와 타이어의 경계 초과, 신호등과 ArUco 정지 미션은 통과 조건에 들어가지 않는다. [시험 결과와 한계](docs/course-validation.md)에 경계 초과 구간과 반복 절차를 기록했다.

```bash
# 통합 저장소에서 실행 첫 줄에 출력된 폴더를 지정한다. Python 3, PyYAML, NumPy 필요
python3 -m tools.wheel_clearance "$sim_run_dir"
```

## 실차 기록 재생

기본 경로는 저장소와 같은 부모 아래의 `data/bags/`다. 별칭은 `sessions.csv`의 `course` 열을 사용한다. `in`, `out`, `in_cam`, `out_cam`, `sign_left`, `sign_right`를 지원한다. 별칭 파일 없이도 Humble SQLite3 bag 디렉터리를 직접 지정할 수 있다.

```bash
./run.sh replay out_cam
./run.sh replay in_cam --debug
./run.sh replay in_cam --tracking-only --debug
./run.sh replay in_cam --roundabout --tracking-only --debug
./run.sh replay in_cam --roundabout --tracking-only --profile
./run.sh replay bag_auto_20260716_004154
./run.sh replay ../data/bags/bag_20260715_211840 --limit 100
SMH_DATA=/mnt/records/data ./run.sh replay in_cam --stride 3
./run.sh replay out_cam --tracking-only --tracker hybrid
```

- OUT·IN 주행 기록 6개는 폴더명으로 경로를 선택한다. 나머지는 기본 IN으로 처리한다. `--route out` 또는 `--route in`으로 지정할 수 있다.
- 프레임은 bag의 기록 시각순으로 처리한다. 재생 속도는 계산 속도에 따르며 추론 명령이 다음 영상을 바꾸지 않는다. `--stride 3`은 0, 3, 6번 순으로 처리한다. 여기에 `--stride-offset 1`을 붙이면 1, 4, 7번 순이다. 건너뛴 영상은 연속 검출 판정에도 들어가지 않는다.
- `--roundabout`은 IN 실차 카메라·차량 설정에 Gazebo에서 쓰는 원호 추적과 흰 차로 복귀 제어를 적용한다. 이때 경로 선택에 쓰이지 않는 방향 화살표 추론을 생략해 `turn`은 `unknown`이다. OpenCV 신호등 판정과 ArUco 검출은 유지한다. Replay의 기본 동작은 실차 설정을 따른다.
- `--profile`은 프레임별 디코딩·인지·제어 시간을 `profile.csv`에, 항목별 중앙값과 95백분위수를 `summary.json`의 `profile_p50_p95_ms`에 기록한다. 실행 속도 비교는 계측과 영상 저장을 끄고 같은 영상과 표본으로 진행한다.
- `--tracking-only`는 오프라인 추종 비교에서만 출발·적색·ArUco 정지 조건을 끈다. `--tracker mask_p|pp|hybrid|stanley`는 일반 구간만 바꾼다. 실차 옵션에 두 기능이 없다.
- 결과는 `runs/replay/<세션>/<실행시각>/` 아래에 쌓인다. `predicted.csv`는 플래너 출력, `recorded.csv`는 원본 제어, `summary.json`은 통계·라이브러리 버전·설정 및 모델 해시를 담는다. 원본 제어가 없으면 헤더만 남는다. `--limit`을 쓰면 마지막 처리 영상까지 읽는다.
- SQLite를 읽기 전용으로 열고 카메라와 참조용 제어만 역직렬화한다. ROS 노드나 통신을 시작하지 않는다. 조이스틱 입력은 무시한다. PC에서는 선택한 bag 한 개를 읽기 전용으로 마운트하고 네트워크를 끈다.

`--debug`는 같은 추론에서 얻은 화면을 `debug.avi`로 저장한다. 왼쪽은 카메라와 판단 상태, 가운데는 조감도(BEV), 오른쪽은 차선·도로 마스크와 녹색 경로, 자홍색 목표점이다. 마스크 추종 중에는 녹색 선이 참고 중심선이다. 영상은 MJPEG 고정 프레임률 미리보기이며 정확한 시각은 CSV의 `stamp_ns`를 사용한다. 진단 영상은 현장 인물과 장소가 포함될 수 있어 로컬에 보관한다.

`--debug`는 `light_audit.csv`에도 프레임별 신호 판정을 기록한다. [대기 원인 분석](docs/traffic-light-audit.md)에 쓰는 후보 판정은 제어에 전달되지 않는다.

같은 세션을 같은 정지 정책으로 두 번 실행한다. 예를 들어 `in_cam --tracking-only`와 여기에 `--roundabout`을 붙인 결과 경로를 아래 두 변수에 넣고, 통합 저장소에서 Python 3과 NumPy로 비교한다. [첫 분기](docs/entry-windows.csv)는 전체 프레임이 필요하다. [IN 회전교차로](docs/roundabout-windows.csv)는 간격과 시작 오프셋이 같은 표본도 지원한다.

```bash
python3 tools/compare_replays.py --split "$baseline_dir" "$candidate_dir"
python3 tools/compare_replays.py --roundabout "$baseline_dir" "$candidate_dir"
python3 tools/compare_replays.py --return-road "$baseline_dir" "$candidate_dir"
```

비교표의 `dsteer`와 `ds_p95`는 연속한 두 표본 사이의 절대 조향 명령 변화량의 평균과 95백분위다. 양쪽 모두 추종 중인 쌍만 사용하며 `none`, `hold_previous`, `stop`을 건너뛰어 연결하지 않는다. 유효한 쌍이 없으면 `None`으로 표시한다. `ms_p50`과 `ms_p95`는 처리 시간(ms)이다.

새 `summary.json`에는 `p95_abs_steer_delta`가 저장된다. 이전 결과는 비교할 때 `predicted.csv`에서 계산한다. 구간 비교는 해당 구간 안의 쌍만 사용한다. 값은 표본 간격의 영향을 받으므로 같은 시간축에서 경로 손실, 정지 횟수와 함께 해석한다.

`--return-road`는 [복귀 구간](docs/return-windows.csv)을 세션 끝까지 평가한다. 원본 첫 프레임부터 생략 없이 재생해야 한다. `--roundabout`으로 같은 구간에 진입했는지 먼저 확인한다.

## D3-G 보드

실차 설정과 [벤치 시험 절차](docs/board-workflow.md)를 먼저 확인한다. 기존 보드 소스와 독립된 폴더에서 빌드한다. D3-G에서도 `test`와 로컬 bag의 `replay`가 가능하다.

```bash
./run.sh build
./run.sh test
./run.sh real
```

`real`은 기본 관찰 모드다. 카메라, 인지, 모니터만 동작하며 `/control` 발행자와 구동 노드가 없다. 실제 카메라가 연결되어 있어야 한다. **현재 구동은 거치 시험 전용이다.** 차체 고정, 모든 바퀴 이격, 주변 정리, 전원 차단 담당자와 연결 상태를 현장에서 다시 확인한 뒤에만 아래 명령을 사용한다.

```bash
./run.sh real --enable-motion
```

기본 IN이며 `--route out`을 추가할 수 있다. 동작 제한과 정지는 소프트웨어로 구현했다. 구동 하드웨어에서 확인할 항목은 [검증 문서](docs/validation.md)에 있다. 정지할 때는 Ctrl+C를 누르고 실제 바퀴 정지와 조향 중립을 확인한다.

## 코드 구조

| 위치 | 책임 |
|---|---|
| [run.sh](run.sh) · [scripts/runtime.sh](scripts/runtime.sh) | 호스트 입력 검사, Docker와 보드 구분, 빌드·실행 |
| [pipeline.py](src/inference/inference/pipeline.py) | 공통 `MainPlanner.step(frame, now_sec=...)`에서 차선·신호·표지·분기와 최종 제어 결정 |
| [inference_node.py](src/inference/inference/inference_node.py) | ROS 카메라 입력과 시각 검사, 허용된 모드의 제어 발행 |
| [실차 launch](src/inference/launch/auto_driving.launch.py) · [시뮬 launch](src/dracer_sim/launch/sim_auto_stack.launch.py) | 같은 인지 노드를 각각 real, sim 프로필로 실행 |
| [dracer_sim](src/dracer_sim/) · [LIMO](vendor/limo_car/) | Gazebo 월드, 카메라 재발행, `/control`에서 `/cmd_vel`로 변환 |
| [Replay](tools/replay.py) · [시뮬 검증](tools/sim_probe.py) | 독립 실행과 관찰 |
| [config](config/) | main_planner.yaml의 profiles, lane_vision.yaml의 HSV, vehicle_config.yaml의 카메라·중립·조향 방향 |
| [patches](patches/) · [weights](weights/) | 공식 Kit 카메라·제어 변경분과 표지 모델 |

기존 팀 작업은 PR로 검토하고 main에 직접 push하지 않는다. 원본 DB3, 사진, 복구 번들, 로컬 실행 결과는 저장소 밖 또는 Git 제외 경로에 둔다.
