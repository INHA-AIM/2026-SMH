# D3-G 보드 점검과 벤치 시험

검증 대상은 TOPST D3-G, Ubuntu 22.04 ARM64, ROS 2 Humble, D-Racer-Kit v1.0.0이다. 2026-12-23에 통합 코드 `b8316ee`로 보드에서 11개 패키지를 새로 빌드하고 테스트 224개를 통과했다. C920e 영상 수신과 모터·서보 실동작은 미확인이다. 트랙 주행용 설정을 확정하려면 별도 시험이 필요하다.

## 녹화 영상으로 확인한 범위

- D3-G와 PC에서 같은 IN·OUT 실차 영상을 9가지 조건으로 재처리했다. 중복 표본을 포함한 3,465행에서 처리 시간을 제외한 예측 CSV가 모두 일치했다. 실차 프로필의 인지 노드에 녹화 영상을 코스별로 8장씩 넣었고 제어 발행자 수는 0이었다. 이 시험은 실제 카메라와 모터를 사용하지 않았다.
- `in_cam`을 6장마다 한 번씩 추종만 비교한 367장 시험에서 기본 실차 설정은 원형 차로를 벗어나는 판단을 하지 못했다. Replay의 `--roundabout`을 사용하면 원본 1080번에서 출구로 전환해 1260번에서 일반 주행 상태로 돌아왔다. [추가 시험](course-validation.md)도 참고한다.
- [설정 파일](../config/main_planner.yaml)의 실차 최대 조향각은 7월 12일 실측값 0.3054 rad다. [현장 설정](archive/main_planner.real_car.yaml)의 0.4266 rad는 팀의 선회반경 기준으로 계산한 값이다. 여섯 녹화에서 이 값만 바꿔 비교하면 출력 포화는 411장에서 143장으로 줄고 경로 유실은 각각 74장이었다. 재사용 전에 실물의 조향각을 확인한다.

## 설치 확인

기존 `~/2026-SMH`, `~/D-Racer-Kit`, `~/2026-SMH-team-new`를 그대로 두고 [새 폴더에 설치](setup.md)한다. 아래 예시는 `~/2026-SMH-integration`에 새로 설치한 경우다. 기존 시험 폴더를 재사용할 때는 커밋과 패키지 경로를 먼저 확인한다. 공식 Kit의 src를 독립적으로 관리한다. 보드에는 colcon, ROS 메시지·launch 및 cv_bridge, Python OpenCV와 ArUco, GStreamer, numpy, PyYAML, onnxruntime, smbus2, Flask, pytest, flock이 필요하다. 설치된 버전과 사용 중인 작업 트리를 확인한다.

```bash
cd ~/2026-SMH-integration
git status --short --branch
./run.sh build
./run.sh test
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 pkg prefix control
ros2 pkg prefix inference
python3 -c 'import cv2, onnxruntime as ort; print(cv2.__version__, hasattr(cv2, "aruco"), ort.__version__)'
for el in v4l2src jpegdec videoscale appsink; do gst-inspect-1.0 "$el" >/dev/null || break; done
```

두 패키지 모두 이 폴더의 install 아래여야 한다. USB 카메라를 연결한 다음 `v4l2-ctl --list-devices`에서 장치 이름과 영상 캡처 기능을 확인한다. [vehicle_config.yaml](../config/vehicle_config.yaml) 기본은 `/dev/video1`, 320×180이다. 인코더·디코더 장치와 구분한다. [Kit 패치](../patches/)의 초기값은 화이트밸런스 3400, gain 4, 초점 29다. 장착 각도와 V4L2 지원 범위를 먼저 확인한다.

## 1. 관찰 모드

기존 보드 프로세스와 다른 제어 노드가 동작 중이면 시험하지 않는다. 카메라 연결을 확인하고 `./run.sh real` 또는 `./run.sh real --route out`으로 시작한다. 별도 터미널에서 같은 작업 트리의 환경을 로드하고 아래를 확인한다.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1
ros2 node list
ros2 topic hz /camera/image/compressed
ros2 topic echo --once /debug/planner
ros2 topic info /control
```

`topic hz`를 Ctrl+C로 끝낸 후 나머지 명령을 실행한다. 카메라·모니터·인지 노드와 영상 갱신을 확인한다. `/control`은 발행자가 0개여야 한다. 모니터가 구독하므로 토픽 이름만으로는 구동 여부를 판단할 수 없다. 현재 모니터는 보드의 5000번 포트에서 동작하도록 설정되어 있어 신뢰하는 네트워크에서 사용한다. 영상 시각, 녹색 출발 대기, 적색 정지, 차선 유실 처리를 관찰하고 종료한다.

## 2. 구동 허용 조건

- 시험 직전에 현장 담당자가 차체 고정, 모든 바퀴의 지면 이격, 주변 정리, 즉시 전원 차단 가능 상태를 다시 확인한다. 카메라와 전원, 배선, I2C 장치, 제어 프로세스 중복 여부를 확인한다.
- 구동 전 `./run.sh test`에서 명령 지연·중복·비정상값·비상 정지·종료·시간 제한 시험이 통과해야 한다. 이 검증은 모의 드라이버를 사용한다.
- 확인 후 `./run.sh real --enable-motion`으로 한 번의 짧은 시험을 한다. 카메라 시야에 정상적인 경로와 출발 신호를 제시한다. 검출이 안 되면 정지 상태를 유지하고 관찰 모드로 돌아간다. 허용 플래그만으로 즉시 출발하지 않는다.
- 조향 중립과 방향, 바퀴 회전, 정지 명령의 실동작을 담당자가 확인한다. 이상 시 즉시 전원을 차단한다. Ctrl+C 후에도 바퀴 정지와 중립, 프로세스 종료를 직접 확인한다. 현장 확인을 마치기 전에는 바닥 주행을 하지 않는다.

## 소프트웨어 동작 범위

| 조건 | 구현 |
|---|---|
| 출발·적색 | 녹색 3프레임 연속 확인, 시간 경과만으로 출발하지 않음. 적색 후 다시 녹색 대기 |
| 경로·영상 | 경로 유실 즉시 정지. 입력 누락, 중복 시각, 디코딩 오류, 실차 영상 나이 0.65초 초과 시 정지하고 새 출발 신호 대기 |
| 조향 | 플래너가 중립 0.1을 더하고 Kit가 그 중립을 기준으로 한 번 반전. 시뮬레이션은 중립 0 |
| Kit | 새 제어 메시지가 0.3초 넘게 없거나 발행자가 한 개가 아니면 제어 타이머가 중립·정지 명령을 보냄. 비상 정지는 재시작 전까지 유지 |
| 거치 시험 | 자율 제어 스로틀 상한 0.12, 첫 양의 출력부터 3초 경과 시 제어 타이머에서 중립·정지. 실행 도구는 출발 대기 포함 30초에 SIGINT 요청 |

이 시간은 소프트웨어가 검사하는 임곗값이다. 실제 정지 지연에는 스케줄링, 타이머 주기, I2C와 장치 응답이 포함된다. 출력 프로세스 자체가 죽거나 멈춘 경우, SSH만 끊긴 경우, 하드웨어 고장은 현장에서 별도로 검증한다. OUT 샘플의 추론 중앙값은 약 340ms로 제어 메시지 감시 간격보다 길다. 실제 발행 간격과 정지 응답을 측정하고, 끊김이 생기면 지연 원인을 먼저 확인한다.
