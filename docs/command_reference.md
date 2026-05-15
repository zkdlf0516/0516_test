# Command Reference

복붙용 명령어만 모아둔 문서입니다.

## Install

```bash
cd /Users/kyle/Desktop/prj_final_0515
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install --no-build-isolation .
cp config/config.example.yaml config/local.yaml
arv --config config/local.yaml init-db
```

## Camera

```bash
arv --config config/local.yaml capture-frame \
  --out data/debug/01_camera_frame.png
```

```bash
arv --config config/local.yaml stream-markers \
  --target marker \
  --save-dir data/samples/raw_frames
```

## ArUco Marker Test

```bash
arv --config config/local.yaml generate-marker \
  --id 10 \
  --out data/debug/marker_10.png
```

```bash
arv --config config/local.yaml detect-markers \
  --image data/debug/marker_10.png \
  --out data/debug/marker_10_detected.png
```

```bash
arv --config config/local.yaml detect-markers \
  --samples 5 \
  --out data/debug/02_detected_from_camera.png
```

## ChArUco

```bash
arv --config config/local.yaml generate-charuco-board \
  --out data/debug/charuco_board.png
```

```bash
arv --config config/local.yaml stream-markers \
  --target charuco \
  --save-dir data/charuco_calib_images \
  --prefix charuco_calib
```

```bash
arv --config config/local.yaml camera-calibrate-charuco \
  --images-dir data/charuco_calib_images \
  --glob "*.png" \
  --id default_camera \
  --min-corners 8 \
  --min-sharpness 0
```

```bash
arv --config config/local.yaml handeye-calibrate-charuco \
  --robot-poses-csv data/handeye/poses.csv \
  --image-dir data/handeye \
  --id default_hand_eye \
  --min-corners 8 \
  --max-target-reprojection-error-px 2.0 \
  --method TSAI
```

## Chessboard Camera Calibration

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

## Single ArUco Hand-Eye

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

## Temporary Bench Test Hand-Eye

```bash
arv --config config/local.yaml save-identity-handeye \
  --id default_hand_eye
```

## Goal Profile

```bash
arv --config config/local.yaml teach-profile \
  --name ladle_01 \
  --marker-ids 10,11
```

```bash
arv --config config/local.yaml list-profiles
```

## Delta

```bash
arv --config config/local.yaml compute-once \
  --profile ladle_01
```

```bash
arv --config config/local.yaml compute-once \
  --profile ladle_01 \
  --samples 10
```

`--samples`는 현재 pose 계산에 사용할 평균 프레임 수입니다. profile이 선택되어 있으면 두 marker ID를 기준으로 샘플을 모으고, 두 marker가 보이는 경우에는 현재 pair fusion pose와 goal pair fusion pose의 차이로 delta를 계산합니다.

```bash
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10
```

```bash
arv --config config/local.yaml stream-delta \
  --profile ladle_01 \
  --samples 10 \
  --imshow
```

`stream-delta`는 실시간 튜닝용입니다. 카메라를 계속 열어둔 상태로 delta를 반복 계산해서 터미널에 출력합니다. `--imshow` 또는 `--gui`를 붙이면 OpenCV `cv2.imshow()` 창에 marker outline/ID/pose 축과 `mode`, `reached_goal`, `active_vision`, delta mm/deg, PLC 스케일 값을 같이 표시합니다.
