# Calibration Workflow

## Camera Calibration With ChArUco

권장 방식입니다.

1. ChArUco board를 생성합니다.

```bash
arv --config config/local.yaml generate-charuco-board \
  --out data/debug/charuco_board.png
```

2. 출력 후 실제 치수를 확인합니다.

`config/local.yaml`:

```yaml
charuco:
  dictionary: DICT_4X4_250
  squares_x: 5
  squares_y: 7
  square_length_m: 0.04
  marker_length_m: 0.02
```

3. 여러 각도/위치에서 board 이미지를 저장합니다.
4. ChArUco calibration을 실행합니다.

```bash
arv --config config/local.yaml camera-calibrate-charuco \
  --images-dir data/charuco_calib_images \
  --id default_camera \
  --min-corners 8 \
  --min-sharpness 0
```

5. 출력의 `metadata.used_images`, `metadata.excluded_images`를 확인합니다.

## Camera Calibration With Chessboard

1. USB 또는 RTSP 카메라를 실제 해상도로 고정합니다.
2. 체스보드를 화면 여러 위치와 각도에서 촬영합니다.
3. 최소 10장, 가능하면 20장 이상을 사용합니다.
4. `camera-calibrate`를 실행해 `camera_matrix`, `dist_coeffs`를 SQLite에 저장합니다.
5. 출력의 `metadata.used_images`, `metadata.excluded_images`를 확인합니다.

체크 포인트:

- 같은 카메라라도 해상도가 바뀌면 다시 calibration합니다.
- 초점/줌이 바뀌어도 다시 calibration합니다.
- 렌즈가 흔들릴 수 있는 구조면 고정 후 calibration합니다.
- 제외된 파일이 많으면 `chessboard_not_found`, `too_blurry`, `image_size_mismatch` 같은 이유를 먼저 봅니다.

## Hand-Eye Calibration With ChArUco

권장 방식입니다.

1. ChArUco board를 설비 쪽에 고정합니다.
2. 로봇을 여러 pose로 이동합니다.
3. 각 pose에서 board 이미지를 저장합니다.
4. 같은 순간의 TCP pose를 CSV에 저장합니다.
5. 실행합니다.

```bash
arv --config config/local.yaml handeye-calibrate-charuco \
  --robot-poses-csv data/handeye/poses.csv \
  --image-dir data/handeye \
  --id default_hand_eye \
  --min-corners 8 \
  --max-target-reprojection-error-px 2.0 \
  --method TSAI
```

6. 출력의 `metadata.used_samples`, `metadata.excluded_samples`를 확인합니다.

## Hand-eye Calibration With Single ArUco Marker

eye-in-hand 구조에서는 카메라가 TCP에 붙어 있으므로 `T_tcp_camera`가 필요합니다.

1. calibration marker를 설비 쪽에 고정합니다.
2. 로봇을 여러 pose로 이동합니다.
3. 각 pose에서 이미지를 저장합니다.
4. 같은 순간의 TCP pose를 CSV에 저장합니다.
5. `handeye-calibrate`를 실행합니다.
6. 출력의 `metadata.used_samples`, `metadata.excluded_samples`를 확인합니다.

좋은 sample 조건:

- 위치만 바꾸지 말고 회전도 바꿉니다.
- marker가 항상 화면 중앙에만 있지 않도록 합니다.
- 너무 비슷한 pose만 모으면 hand-eye 결과가 불안정해집니다.
- 제외된 sample이 많으면 marker ID, marker size, dictionary, reprojection error 기준을 확인합니다.

## Image preprocessing

기본은 grayscale만 사용합니다.

현장 이미지가 거칠 때만 아래를 하나씩 켭니다.

- `use_clahe`: 국부 대비 개선
- `sharpen`: 엣지 강조
- `adaptive_threshold`: 조명 편차가 심할 때 이진화

한 번에 다 켜면 오히려 marker corner가 망가질 수 있으므로 하나씩 비교합니다.
