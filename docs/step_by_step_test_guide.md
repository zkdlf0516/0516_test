# Step-by-Step Test Guide

이 문서는 “무엇부터 실행해야 하는지”만 보는 실험 순서표입니다.

명령어만 빠르게 복사하고 싶으면 [command_reference.md](/Users/kyle/Desktop/prj_final_0515/docs/command_reference.md)를 보세요.

큰 원칙:

- 로봇 없이 가능한 테스트를 먼저 합니다.
- 카메라 calibration이 되기 전에는 3D pose/delta를 믿지 않습니다.
- hand-eye calibration이 되기 전에는 TCP 기준 delta를 실제 로봇에 적용하지 않습니다.
- `compute-once` 결과를 로봇에 보내기 전에는 반드시 사람이 방향과 크기를 검토합니다.

## 전체 순서

| 단계 | 목적 | 필요한 장비 | 핵심 명령 |
| --- | --- | --- | --- |
| 0 | 설치/DB 확인 | PC | `arv init-db` |
| 1 | 카메라가 열리는지 확인 | USB/RTSP 카메라 | `arv capture-frame` |
| 2 | 마커 ID가 잡히는지 확인/샘플 저장 | 카메라 + 출력/화면 마커 | `arv generate-marker`, `arv detect-markers`, `arv stream-markers` |
| 3 | 카메라 내부 파라미터 구하기 | 카메라 + ChArUco board 권장 | `arv camera-calibrate-charuco` |
| 4 | hand-eye calibration | 로봇 + 고정 ChArUco board 권장 | `arv handeye-calibrate-charuco` |
| 5 | marker pair goal profile 저장 | 로봇 + 실제 레들 marker 2개 | `arv teach-profile` |
| 6 | 현재 pose delta 보기 | 로봇/카메라 + marker | `arv compute-once` |

## 0. 설치와 DB 확인

```bash
cd /Users/kyle/Desktop/prj_final_0515
source .venv/bin/activate
pip install -r requirements.txt
pip install --no-build-isolation .
cp config/config.example.yaml config/local.yaml
arv --config config/local.yaml init-db
```

성공 기준:

- `database ready: ...vision_profiles.sqlite`가 출력됩니다.

## 1. 카메라 프레임 저장

먼저 `config/local.yaml`에서 카메라를 고릅니다.

USB 카메라:

```yaml
camera:
  source: usb
  usb_index: 0
  width: 1280
  height: 720
```

RTSP 카메라:

```yaml
camera:
  source: rtsp
  rtsp_url: "rtsp://user:password@192.168.0.10:554/stream1"
```

프레임 저장:

```bash
arv --config config/local.yaml capture-frame \
  --out data/debug/01_camera_frame.png
```

성공 기준:

- `data/debug/01_camera_frame.png` 파일이 생깁니다.
- 이미지가 검정 화면이 아니고, 초점/밝기가 대략 맞습니다.
- 출력 JSON의 `camera.actual_width`, `camera.actual_height`, `camera.actual_fps`를 확인합니다.

실패하면:

- USB 카메라는 `usb_index: 0`, `1`, `2`를 바꿔봅니다.
- RTSP는 URL, 계정, 네트워크, 방화벽을 확인합니다.
- 카메라 앱에서 이미 카메라를 점유하고 있으면 종료합니다.

## 2. 마커 ID 검출 테스트

테스트용 marker를 만듭니다.

```bash
arv --config config/local.yaml generate-marker \
  --id 10 \
  --out data/debug/marker_10.png
```

생성한 이미지 자체가 검출되는지 확인합니다.

```bash
arv --config config/local.yaml detect-markers \
  --image data/debug/marker_10.png \
  --out data/debug/marker_10_detected.png
```

실제 카메라에 마커를 보여주고 검출합니다.

```bash
arv --config config/local.yaml detect-markers \
  --samples 5 \
  --out data/debug/02_detected_from_camera.png
```

실시간 창으로 보면서 raw frame을 저장하려면:

```bash
arv --config config/local.yaml stream-markers \
  --target marker \
  --save-dir data/samples/raw_frames
```

조작:

- `SPACE`: 현재 원본 프레임 저장
- `q` 또는 `ESC`: 종료

저장된 raw frame은 debug 그림이 없는 원본 이미지이므로, 이후 calibration 샘플이나 마커 검출 실험에 사용할 수 있습니다.

ChArUco board를 수집할 때는 `--target charuco`를 사용합니다.

```bash
arv --config config/local.yaml stream-markers \
  --target charuco \
  --save-dir data/charuco_calib_images \
  --prefix charuco_calib
```

성공 기준:

- JSON 출력의 `detected_id_counts`에 원하는 ID가 보입니다.
- `02_detected_from_camera.png`에 marker 테두리와 ID가 그려져 있습니다.

실패하면:

- `config/local.yaml`의 `marker.dictionary`가 생성한 마커와 같은지 봅니다.
- 마커가 너무 작으면 크게 출력하거나 카메라를 가까이 둡니다.
- 초점이 흐리면 pose 계산도 흔들리므로 먼저 초점을 맞춥니다.

## 3. 카메라 내부 파라미터 구하기

권장 방식은 ChArUco board입니다.

ChArUco board 생성:

```bash
arv --config config/local.yaml generate-charuco-board \
  --out data/debug/charuco_board.png
```

생성한 이미지를 출력한 뒤, 실제 출력물의 한 칸 길이가 `config/local.yaml`의 `charuco.square_length_m`와 맞는지 확인합니다.

```yaml
charuco:
  dictionary: DICT_4X4_250
  squares_x: 5
  squares_y: 7
  square_length_m: 0.04
  marker_length_m: 0.02
```

ChArUco 이미지들을 여러 장 저장한 뒤 실행합니다.

```bash
arv --config config/local.yaml camera-calibrate-charuco \
  --images-dir data/charuco_calib_images \
  --glob "*.png" \
  --id default_camera \
  --min-corners 8 \
  --min-sharpness 0
```

성공 기준:

- `saved_camera_calibration`이 출력됩니다.
- `rms_error`가 너무 크지 않습니다. 처음 목표는 대략 `0.5 px` 이하입니다.
- `metadata.valid_image_count`로 실제 사용된 샘플 수를 확인합니다.
- `metadata.excluded_images`에서 제외된 파일과 이유를 확인합니다.

기존 chessboard 방식도 남겨두었습니다.

체스보드 이미지를 여러 장 저장합니다.

추천:

- 최소 10장, 가능하면 20장 이상
- 화면 중앙/가장자리 모두 포함
- 정면뿐 아니라 기울어진 각도 포함

실행:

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

주의:

- `board-cols`, `board-rows`는 체스보드 칸 수가 아니라 내부 코너 수입니다.
- 해상도, 초점, 렌즈 위치가 바뀌면 다시 calibration합니다.

## 4. Hand-eye calibration

목적:

- 카메라가 TCP에 대해 어디에 붙어 있는지 `T_tcp_camera`를 구합니다.

필요 데이터:

- 고정 ChArUco board 이미지 여러 장
- 각 이미지 촬영 순간의 로봇 TCP pose

CSV 예:

```csv
image,x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg
he_001.png,120.0,55.0,810.0,1.2,0.1,30.5
he_002.png,135.0,80.0,790.0,2.0,-1.1,33.0
```

ChArUco 방식 실행:

```bash
arv --config config/local.yaml handeye-calibrate-charuco \
  --robot-poses-csv data/handeye/poses.csv \
  --image-dir data/handeye \
  --id default_hand_eye \
  --min-corners 8 \
  --max-target-reprojection-error-px 2.0 \
  --method TSAI
```

기존 단일 ArUco marker 방식도 남겨두었습니다.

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

성공 기준:

- `saved_hand_eye_calibration`이 출력됩니다.
- `T_tcp_camera` 값이 저장됩니다.
- `metadata.valid_sample_count`로 실제 사용된 샘플 수를 확인합니다.
- `metadata.excluded_samples`에서 제외된 파일과 이유를 확인합니다.

주의:

- 비슷한 pose만 모으면 결과가 불안정합니다.
- 위치 변화와 회전 변화를 모두 포함하세요.
- 실제 로봇 적용 전에는 delta 방향 테스트를 별도로 해야 합니다.

## 5. Marker pair goal profile 저장

로봇을 실제 pre-coupling 정위치에 둡니다.

이때 비전이 보는 marker 2개의 pose가 “정답 모습”입니다.

```bash
arv --config config/local.yaml teach-profile \
  --name ladle_01 \
  --marker-ids 10,11
```

성공 기준:

- `saved_profile`이 출력됩니다.
- `arv --config config/local.yaml list-profiles`에 profile이 보입니다.

주의:

- 이 명령은 로봇이 이미 정확한 위치에 있을 때만 실행합니다.
- marker를 다시 붙이면 profile도 다시 티칭해야 합니다.

## 6. 현재 pose delta 보기

```bash
arv --config config/local.yaml compute-once \
  --profile ladle_01
```

평균 프레임 수를 늘리고 싶으면:

```bash
arv --config config/local.yaml compute-once \
  --profile ladle_01 \
  --samples 10
```

출력에서 가장 먼저 볼 것:

- `mode`
- `reached_goal`
- `active_vision`
- `delta`
- `plc_fields`

상태 해석:

| mode | 의미 |
| --- | --- |
| `PAIR_TRACKING` | marker 2개 기반 delta, 아직 goal 밖 |
| `SINGLE_MARKER` | marker 1개 기반 delta, success는 금지 |
| `PAIR_TRACKING_CLAMPED` | marker 2개 기반 delta가 1회 이동 제한을 넘어, 각 축별 최대치로 잘라서 전송 |
| `SINGLE_MARKER_CLAMPED` | marker 1개 기반 delta가 1회 이동 제한을 넘어, 각 축별 최대치로 잘라서 전송 |
| `SUCCESS` | marker 2개가 허용오차 안, delta는 0 |
| `NOT_FOUND` | profile marker가 안 보임 |
| `NO_PROFILE` | 검출 ID와 맞는 profile 없음 |

`*_CLAMPED`는 실패가 아닙니다. 예를 들어 X축 잔여 오차가 110 mm이고 1회 이동 제한이 100 mm라면, 비전은 `100.00 mm`만 보냅니다. 로봇이 이동 후 다시 비전에 요청하면 남은 오차를 새로 계산합니다.

`--samples` 또는 `runtime.compute_samples`는 compute 단계에서 사용할 평균 프레임 수입니다. profile이 선택되어 있으면 해당 profile의 marker 2개를 기준으로 샘플을 모으고, 2개가 보일 때는 현재 marker pair를 하나의 fusion pose로 만든 뒤 goal fusion pose와 비교합니다.

실시간으로 delta를 계속 보고 싶으면:

```bash
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10
```

OpenCV `imshow` 창으로 카메라 화면과 delta overlay를 같이 보고 싶으면:

```bash
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10 \
  --imshow
```

`stream-delta`는 로봇에 값을 보내지 않습니다. 사람이 delta 방향, 크기, marker 검출 안정성을 눈으로 확인하기 위한 튜닝 명령입니다.

`imshow` 창에서는 marker outline, marker ID, 중심점, pose 축도 같이 렌더링됩니다. outline은 2D 검출 결과이고, pose 축은 실제 delta 계산에 사용할 수 있는 marker pose입니다.

PLC 필드 스케일:

- `delta_x/y/z`: 실제 mm 값 `* 100`
- `roll_rx`, `pitch_ry`, `yaw_rz`: 실제 degree 값 `* 100`

## 처음 로봇에 적용하기 전 체크리스트

- `capture-frame` 이미지가 선명하다.
- `detect-markers`에서 marker 2개 ID가 안정적으로 잡힌다.
- camera calibration RMS가 납득 가능한 수준이다.
- hand-eye calibration sample이 충분하다.
- `teach-profile`은 실제 pre-coupling 정위치에서 수행했다.
- `compute-once` delta 방향이 사람이 봐도 상식과 맞다.
- 첫 로봇 이동은 낮은 속도/짧은 거리/감시 상태에서 한다.
