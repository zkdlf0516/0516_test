# AR Robot Vision

Eye-in-hand 카메라로 AR marker / ChArUco board를 검출해서 로봇 TCP 기준 보정값 `dx, dy, dz, rx, ry, rz`를 계산하는 프로젝트입니다.

이 README는 **실행 순서**, **실시간 delta 확인 방법**, **코드 구조**가 먼저 보이도록 정리했습니다.

주요 목적:

- RTSP/USB 카메라에서 marker 또는 ChArUco board를 검출합니다.
- camera intrinsic calibration과 hand-eye calibration 결과를 저장합니다.
- marker pair goal profile을 티칭합니다.
- 현재 marker pose와 goal pose 차이로 로봇 TCP 기준 delta pose를 계산합니다.
- PLC로 보낼 수 있는 scale field도 함께 출력합니다.

중요 제어 규칙:

- marker 2개 검출 + 허용오차 이내: `SUCCESS`, delta는 0
- marker 2개 검출 + 허용오차 밖: `PAIR_TRACKING`, delta 전송
- marker 1개 검출 + profile 있음: `SINGLE_MARKER`, delta 전송, success 금지
- marker 미검출/profile 없음: fail 응답, delta 0
- 1회 이동 제한 초과: fail이 아니라 `*_CLAMPED`로 최대 이동량까지만 전송

## 0. 설치

```bash
cd /Users/kyle/Desktop/prj_final_0515
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install --no-build-isolation .
cp config/config.example.yaml config/local.yaml
arv --config config/local.yaml init-db
```

설치 확인:

```bash
arv --help
```

Anaconda Python에서는 `pip install -e .`가 꼬일 수 있어서 이 프로젝트는 아래 명령을 사용합니다.

```bash
pip install --no-build-isolation .
```

코드를 수정한 뒤 `arv` 명령에 반영하려면 같은 명령을 한 번 더 실행하세요.

## 1. 설정 파일 수정

설정 파일:

```bash
open config/local.yaml
```

USB 카메라 예시:

```yaml
camera:
  source: usb
  usb_index: 0
  rtsp_url: ""
  image_path: ""
  width: 1280
  height: 720
  fps: 30
  warmup_frames: 5
```

RTSP 카메라 예시:

```yaml
camera:
  source: rtsp
  usb_index: 0
  rtsp_url: "rtsp://user:password@192.168.0.10:554/stream1"
  image_path: ""
  width: 1280
  height: 720
  fps: 30
  warmup_frames: 5
```

ChArUco board 설정 예시:

```yaml
charuco:
  dictionary: DICT_4X4_250
  squares_x: 5
  squares_y: 7
  square_length_m: 0.04
  marker_length_m: 0.02
```

`square_length_m`, `marker_length_m`는 **출력된 종이의 실제 치수**와 맞아야 합니다.

## 2. 카메라 연결 확인

한 장 저장:

```bash
arv --config config/local.yaml capture-frame \
  --out data/debug/01_camera_frame.png
```

결과 확인:

```bash
open data/debug/01_camera_frame.png
```

출력 JSON에서 확인할 것:

- `camera.actual_width`
- `camera.actual_height`
- `camera.actual_fps`

macOS에서 USB 카메라 권한 에러가 나면 터미널 또는 Anaconda/Python에 카메라 권한을 허용해야 합니다.

## 3. 일반 ArUco marker 검출 테스트

테스트용 marker 생성:

```bash
arv --config config/local.yaml generate-marker \
  --id 10 \
  --out data/debug/marker_10.png
```

생성한 이미지 자체가 검출되는지 확인:

```bash
arv --config config/local.yaml detect-markers \
  --image data/debug/marker_10.png \
  --out data/debug/marker_10_detected.png
```

카메라 영상에서 marker 검출:

```bash
arv --config config/local.yaml detect-markers \
  --samples 5 \
  --out data/debug/02_detected_from_camera.png
```

실시간 창으로 확인하면서 raw frame 저장:

```bash
arv --config config/local.yaml stream-markers \
  --target marker \
  --save-dir data/samples/raw_frames
```

조작:

- `SPACE`: 현재 raw frame 저장
- `q` 또는 `ESC`: 종료

저장된 raw frame은 디버그 그림이 없는 원본 이미지입니다.

## 4. ChArUco board 생성

카메라 내부 파라미터와 hand-eye calibration은 ChArUco 방식을 권장합니다.

ChArUco board 이미지 생성:

```bash
arv --config config/local.yaml generate-charuco-board \
  --out data/debug/charuco_board.png
```

출력해서 사용할 경우:

```bash
open data/debug/charuco_board.png
```

주의:

- 출력 후 실제 한 칸 길이를 재세요.
- 실제 한 칸 길이가 40 mm면 `square_length_m: 0.04`입니다.
- 출력 크기가 달라지면 `config/local.yaml`의 ChArUco 치수도 맞춰야 합니다.

## 5. ChArUco calibration 이미지 수집

실시간 창을 띄우고 `SPACE`로 raw frame을 저장합니다.

```bash
arv --config config/local.yaml stream-markers \
  --target charuco \
  --save-dir data/charuco_calib_images \
  --prefix charuco_calib
```

촬영 팁:

- 최소 10장, 가능하면 20장 이상
- 화면 중앙/가장자리 모두 포함
- 정면뿐 아니라 기울어진 각도 포함
- 너무 흔들리거나 흐린 이미지는 피함

저장 확인:

```bash
ls -lh data/charuco_calib_images
```

## 6. 카메라 내부 파라미터 구하기

ChArUco 방식:

```bash
arv --config config/local.yaml camera-calibrate-charuco \
  --images-dir data/charuco_calib_images \
  --glob "*.png" \
  --id default_camera \
  --min-corners 8 \
  --min-sharpness 0
```

출력에서 확인할 것:

- `rms_error`: 낮을수록 좋음
- `metadata.valid_image_count`: 실제 사용된 이미지 수
- `metadata.excluded_image_count`: 제외된 이미지 수
- `metadata.excluded_images`: 제외된 파일과 이유

기존 chessboard 방식:

```bash
arv --config config/local.yaml camera-calibrate \
  --images-dir data/camera_calib_images \
  --glob "*.png" \
  --id default_camera \
  --board-cols 9 \
  --board-rows 6 \
  --square-size-m 0.025 \
  --min-sharpness 0
```

## 7. Hand-eye calibration 데이터 준비

로봇을 여러 pose로 움직이면서, 각 pose에서 ChArUco board 이미지를 저장합니다.

이미지 저장 폴더 예시:

```bash
mkdir -p data/handeye
```

이미지 파일 예시:

```text
data/handeye/he_001.png
data/handeye/he_002.png
data/handeye/he_003.png
```

각 이미지 촬영 순간의 로봇 TCP pose를 CSV로 작성합니다.

CSV 파일:

```bash
open data/handeye/poses.csv
```

CSV 형식:

```csv
image,x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg
he_001.png,120.0,55.0,810.0,1.2,0.1,30.5
he_002.png,135.0,80.0,790.0,2.0,-1.1,33.0
he_003.png,150.0,60.0,805.0,-1.5,1.0,28.0
```

의미:

- `image`: `data/handeye` 기준 이미지 파일명
- `x_mm`, `y_mm`, `z_mm`: 로봇 base 기준 TCP 위치
- `rx_deg`, `ry_deg`, `rz_deg`: ABB Euler ZYX 값을 `rx, ry, rz` 순서로 적은 값

권장:

- 최소 10개 pose 이상
- 위치 변화와 회전 변화를 모두 포함
- 비슷한 pose만 반복하지 않기

## 8. Hand-eye calibration 실행

ChArUco 방식:

```bash
arv --config config/local.yaml handeye-calibrate-charuco \
  --robot-poses-csv data/handeye/poses.csv \
  --image-dir data/handeye \
  --id default_hand_eye \
  --min-corners 8 \
  --max-target-reprojection-error-px 2.0 \
  --method TSAI
```

출력에서 확인할 것:

- `T_tcp_camera`: TCP 기준 카메라 위치/자세
- `metadata.valid_sample_count`: 실제 사용된 샘플 수
- `metadata.excluded_sample_count`: 제외된 샘플 수
- `metadata.excluded_samples`: 제외된 파일과 이유

기존 단일 ArUco marker 방식:

```bash
arv --config config/local.yaml handeye-calibrate \
  --robot-poses-csv data/handeye/poses.csv \
  --image-dir data/handeye \
  --id default_hand_eye \
  --target-marker-id 99 \
  --target-marker-size-m 0.10 \
  --max-target-reprojection-error-px 2.0 \
  --method TSAI
```

로봇 없이 책상 테스트만 할 때 임시 hand-eye 저장:

```bash
arv --config config/local.yaml save-identity-handeye \
  --id default_hand_eye
```

주의: identity hand-eye는 실제 로봇 운전용이 아닙니다.

## 9. 레들 marker pair goal profile 티칭

로봇을 실제 pre-coupling 정위치에 둡니다.

예: 레들 1번 marker ID가 `10,11`일 때:

```bash
arv --config config/local.yaml teach-profile \
  --name ladle_01 \
  --marker-ids 10,11
```

profile 목록 확인:

```bash
arv --config config/local.yaml list-profiles
```

주의:

- 로봇이 정확한 pre-coupling 위치에 있을 때만 실행하세요.
- marker를 다시 붙이면 profile도 다시 티칭해야 합니다.

## 10. 현재 pose delta 계산

한 번 계산:

```bash
arv --config config/local.yaml compute-once \
  --profile ladle_01
```

여러 프레임 평균을 더 많이 쓰고 싶을 때:

```bash
arv --config config/local.yaml compute-once \
  --profile ladle_01 \
  --samples 10
```

출력에서 볼 것:

- `mode`
- `reached_goal`
- `active_vision`
- `delta`
- `plc_fields`

상태 의미:

| mode | 의미 |
| --- | --- |
| `PAIR_TRACKING` | marker 2개 기반 delta, 아직 goal 밖 |
| `SINGLE_MARKER` | marker 1개 기반 delta, success 금지 |
| `PAIR_TRACKING_CLAMPED` | marker 2개 기반 delta가 1회 이동 제한을 넘어, 각 축별 최대치로 잘라서 전송 |
| `SINGLE_MARKER_CLAMPED` | marker 1개 기반 delta가 1회 이동 제한을 넘어, 각 축별 최대치로 잘라서 전송 |
| `SUCCESS` | marker 2개가 허용오차 안, delta는 0 |
| `NOT_FOUND` | profile marker가 안 보임 |
| `NO_PROFILE` | 검출 ID와 맞는 profile 없음 |

`*_CLAMPED`는 실패가 아닙니다. 예를 들어 X축으로 110 mm 이동해야 하는데 로봇 1회 요청 제한이 100 mm라면, 비전은 X축 `100.00 mm`를 보냅니다. 로봇이 이동 후 다시 요청하면 남은 오차를 새 이미지 기준으로 다시 계산합니다.

`--samples` 또는 `runtime.compute_samples`는 compute 단계에서 사용할 평균 프레임 수입니다. profile이 선택되어 있으면 해당 profile의 marker 2개를 기준으로 샘플을 모으고, 2개가 보일 때는 현재 marker pair를 하나의 fusion pose로 만든 뒤 goal fusion pose와 비교합니다.

PLC 필드 스케일:

- `delta_x`, `delta_y`, `delta_z`: 실제 mm 값 `* 100`
- `roll_rx`, `pitch_ry`, `yaw_rz`: 실제 degree 값 `* 100`

## 11. 실시간 delta pose 확인

터미널에서 실시간으로 delta를 계속 보고 싶으면:

```bash
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10
```

OpenCV `cv2.imshow()` 창에서 카메라 영상과 delta overlay를 같이 보고 싶으면:

```bash
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10 \
  --imshow
```

`imshow` 창에 표시되는 값:

- 실시간 marker outline
- marker ID와 중심점
- pose 계산에 성공한 marker의 3D 축
- `mode`
- `reached_goal`
- `active_vision`
- `dx, dy, dz` mm
- `rx, ry, rz` degree
- PLC scale field
- marker별 sample count

종료:

- `q`
- `ESC`

`stream-delta`는 로봇에 값을 보내지 않습니다. 사람이 방향, 크기, marker 검출 안정성을 확인하는 튜닝용 명령입니다.

## 12. 코드 구조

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

어디를 고치면 되는지:

- 카메라/RTSP/USB 입력 문제: `ar_robot_vision/vision/camera.py`
- marker 검출 문제: `ar_robot_vision/vision/detector.py`
- ChArUco 검출/보드 문제: `ar_robot_vision/vision/charuco.py`
- camera/hand-eye calibration 절차: `ar_robot_vision/calibration/tools.py`
- delta 판단 기준, success/fail/clamp 규칙: `ar_robot_vision/core/solver.py`
- profile/calibration 저장: `ar_robot_vision/core/storage.py`
- PLC scale 또는 향후 통신 모듈: `ar_robot_vision/network/`
- 새 CLI 명령 추가: `ar_robot_vision/app/cli.py`

## 13. 전체 명령 요약

```bash
# install
cd /Users/kyle/Desktop/prj_final_0515
source .venv/bin/activate
pip install -r requirements.txt
pip install --no-build-isolation .
cp config/config.example.yaml config/local.yaml
arv --config config/local.yaml init-db

# camera test
arv --config config/local.yaml capture-frame --out data/debug/01_camera_frame.png

# marker streaming and raw sample save
arv --config config/local.yaml stream-markers --target marker --save-dir data/samples/raw_frames

# charuco board
arv --config config/local.yaml generate-charuco-board --out data/debug/charuco_board.png

# camera calibration
arv --config config/local.yaml camera-calibrate-charuco \
  --images-dir data/charuco_calib_images \
  --id default_camera

# hand-eye calibration
arv --config config/local.yaml handeye-calibrate-charuco \
  --robot-poses-csv data/handeye/poses.csv \
  --image-dir data/handeye \
  --id default_hand_eye

# teach marker pair
arv --config config/local.yaml teach-profile \
  --name ladle_01 \
  --marker-ids 10,11

# compute delta
arv --config config/local.yaml compute-once \
  --profile ladle_01

# live delta in terminal
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10

# live delta with OpenCV imshow overlay
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10 \
  --imshow
```

## 14. 더 자세한 문서

- [docs/step_by_step_test_guide.md](/Users/kyle/Desktop/prj_final_0515/docs/step_by_step_test_guide.md): 테스트 순서
- [docs/command_reference.md](/Users/kyle/Desktop/prj_final_0515/docs/command_reference.md): 복붙용 명령어 모음
- [docs/camera_test_guide.md](/Users/kyle/Desktop/prj_final_0515/docs/camera_test_guide.md): 카메라/마커 테스트
- [docs/calibration_workflow.md](/Users/kyle/Desktop/prj_final_0515/docs/calibration_workflow.md): calibration 절차
- [docs/code_reading_guide.md](/Users/kyle/Desktop/prj_final_0515/docs/code_reading_guide.md): 코드 구조와 읽는 순서

## 15. Python 예제

CLI가 익숙하지 않으면 아래 예제를 순서대로 봐도 됩니다.

- [examples/01_camera_and_marker_test.py](/Users/kyle/Desktop/prj_final_0515/examples/01_camera_and_marker_test.py)
- [examples/02_charuco_camera_calibration_example.py](/Users/kyle/Desktop/prj_final_0515/examples/02_charuco_camera_calibration_example.py)
- [examples/02_camera_calibration_example.py](/Users/kyle/Desktop/prj_final_0515/examples/02_camera_calibration_example.py)
- [examples/03_teach_profile_example.py](/Users/kyle/Desktop/prj_final_0515/examples/03_teach_profile_example.py)
- [examples/04_compute_delta_example.py](/Users/kyle/Desktop/prj_final_0515/examples/04_compute_delta_example.py)
