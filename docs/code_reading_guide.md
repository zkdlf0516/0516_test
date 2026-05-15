# Code Reading Guide

이 문서는 “코드를 어디부터 읽어야 하는지”를 설명합니다.

처음에는 모든 파일을 동시에 보지 마세요. 아래 순서로 보면 덜 헷갈립니다.

## 1. 전체 구조

```text
ar_robot_vision/
  app/
    cli.py                  # arv 명령어 실행 진입점
  core/
    config.py               # config/local.yaml 읽기
    solver.py               # marker pose -> TCP delta/status 판단
    storage.py              # SQLite 저장소
    transforms.py           # 좌표계/회전/Euler 변환
    types.py                # 프로젝트 공통 데이터 구조
  vision/
    camera.py               # USB/RTSP/image frame 입력
    detector.py             # ArUco/AprilTag pose 검출
    charuco.py              # ChArUco board 검출/pose
    marker_debug.py         # marker ID 확인용 디버그 도구
    preprocessing.py        # CLAHE/sharpen 등 영상 전처리
  calibration/
    tools.py                # camera calibration, hand-eye calibration
  network/
    plc_protocol.py         # PLC scale/응답 필드 helper
  cli.py                    # 기존 arv entrypoint 호환 wrapper
```

## 2. 먼저 볼 파일

### `ar_robot_vision/app/cli.py`

역할:

- 사용자가 실행하는 `arv ...` 명령을 정의합니다.
- 어떤 명령이 어떤 내부 함수를 호출하는지 볼 수 있습니다.

먼저 볼 함수:

- `main()`: CLI 명령 목록
- `_dispatch()`: 명령별 분기
- `_stream_markers()`: 마커 검출 실시간 확인
- `_teach_profile()`: goal profile 저장
- `_compute_once()`: PLC 응답 1회 계산
- `_stream_delta()`: 실시간 delta 튜닝 화면/터미널 출력

### `ar_robot_vision/core/solver.py`

역할:

- marker pose를 PLC로 보낼 delta와 상태값으로 바꿉니다.
- 이 프로젝트의 가장 중요한 판단 로직입니다.

먼저 볼 함수:

- `PoseSolver.solve()`

이 함수의 핵심:

```text
현재 marker pose - 티칭 goal marker pose = robot TCP가 움직일 delta
```

2개 marker가 보이면 현재 marker pair를 하나의 fusion pose로 만들고, goal pair fusion pose와 비교합니다. 1개 marker만 보이면 그 marker 하나로 delta를 계산하지만 success는 내지 않습니다.

## 3. 그 다음 볼 파일

### `ar_robot_vision/vision/detector.py`

역할:

- 이미지에서 marker를 찾습니다.
- 카메라 calibration 값을 사용해 marker의 3D pose를 구합니다.

중요 개념:

- `detectMarkers`: 2D 이미지에서 marker 네 모서리 찾기
- `solvePnP`: 2D 모서리 + 실제 marker 크기로 3D pose 계산
- `T_camera_marker`: marker 좌표계를 camera 좌표계로 옮기는 4x4 matrix

### `ar_robot_vision/core/transforms.py`

역할:

- 좌표계 변환, 회전 평균, ABB Euler ZYX 변환을 담당합니다.

중요 약속:

```text
T_a_b = b 좌표계의 점을 a 좌표계로 변환하는 행렬
```

예:

```text
T_camera_marker = marker 좌표를 camera 좌표로 변환
T_tcp_camera = camera 좌표를 TCP 좌표로 변환
```

## 4. 나중에 볼 파일

### `ar_robot_vision/calibration/tools.py`

역할:

- camera intrinsic calibration
- ChArUco camera calibration
- ArUco/ChArUco hand-eye calibration

처음부터 이 파일을 깊게 읽기보다, 실제 calibration 데이터를 모을 때 보세요.

### `ar_robot_vision/core/storage.py`

역할:

- SQLite에 calibration/profile을 저장합니다.

초보자 입장에서는 SQL을 몰라도 됩니다. 이 파일은 “저장 담당”이라고만 이해해도 충분합니다.

### `ar_robot_vision/core/config.py`

역할:

- YAML 설정 파일을 Python 객체로 읽습니다.

사용자는 주로 `config/local.yaml`만 수정하면 됩니다.

### `ar_robot_vision/vision/camera.py`

역할:

- USB, RTSP, image 파일 입력을 같은 방식으로 읽게 해줍니다.

### `ar_robot_vision/network/plc_protocol.py`

역할:

- 비전 결과를 PLC short field scale에 맞춰 다루는 helper입니다.
- 실제 TCP/IP, Modbus, socket 서버를 붙일 때는 이 `network/` 아래에 추가하는 것이 자연스럽습니다.

## 5. 한 번의 `compute-once` 흐름

```text
사용자 명령:
arv compute-once --profile ladle_01

app/cli.py
  -> core/config.py로 config/local.yaml 읽기
  -> core/storage.py로 SQLite에서 profile 읽기
  -> core/storage.py로 camera calibration 읽기
  -> core/storage.py로 hand-eye calibration 읽기
  -> vision/camera.py로 frame 캡처
  -> vision/detector.py로 marker pose 계산
  -> core/solver.py로 delta/status 계산
  -> network/plc_protocol.py 형식에 맞는 PLC 필드 출력
```

`stream-delta`도 같은 계산을 사용하지만, 카메라를 계속 열어둔 채 최근 N프레임 marker pose를 rolling average해서 터미널 또는 OpenCV `cv2.imshow()` overlay로 반복 표시합니다. `imshow` 화면에는 marker outline/ID/pose 축과 delta 값이 같이 그려집니다. 로봇/PLC로 값을 보내는 명령은 아니고 튜닝용입니다.

## 6. 어디를 고치면 되는가

- 카메라/RTSP/USB 입력 문제: `vision/camera.py`
- marker 검출 파라미터나 AprilTag 실험: `vision/detector.py`, `vision/marker_debug.py`
- ChArUco 검출/보드 문제: `vision/charuco.py`
- camera/hand-eye calibration 절차: `calibration/tools.py`
- delta 판단 기준, success/fail/clamp 규칙: `core/solver.py`
- 저장 방식, profile 검색 방식: `core/storage.py`
- PLC 통신 또는 field scale: `network/plc_protocol.py`
- 새 CLI 명령 추가: `app/cli.py`

## 7. 가장 중요한 코드 흐름

`core/solver.py` 안의 이 흐름이 핵심입니다.

```python
fused_camera_delta = fused_current_pose @ invert_transform(fused_goal_pose)
tcp_delta = T_tcp_camera @ fused_camera_delta @ invert_transform(T_tcp_camera)
```

뜻:

```text
1. 현재 카메라에서 보이는 marker pair 모습과
2. 티칭 때 카메라에서 보였던 marker pair 모습을 비교해서
3. 그 차이를 TCP 기준 이동량으로 바꾼다.
```
