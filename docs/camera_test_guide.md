# Camera Test Guide

이 문서는 실제 USB/RTSP 카메라로 처음 테스트할 때 보는 순서입니다.

중요한 점:

- `capture-frame`, `generate-marker`, `detect-markers`는 camera calibration 전에 할 수 있습니다.
- `teach-profile`, `compute-once`는 camera calibration과 hand-eye calibration이 필요합니다.
- 처음에는 로봇을 움직이지 말고, 카메라/마커/설정만 확인하세요.

## 1. 설정 파일 준비

```bash
cd /Users/kyle/Desktop/prj_final_0515
source .venv/bin/activate
cp config/config.example.yaml config/local.yaml
```

USB 카메라라면 [config/local.yaml](/Users/kyle/Desktop/prj_final_0515/config/config.example.yaml)에서:

```yaml
camera:
  source: usb
  usb_index: 0
  width: 1280
  height: 720
```

RTSP 카메라라면:

```yaml
camera:
  source: rtsp
  rtsp_url: "rtsp://user:password@192.168.0.10:554/stream1"
```

## 2. 테스트용 마커 PNG 만들기

예를 들어 ID 10 마커를 만듭니다.

```bash
arv --config config/local.yaml generate-marker \
  --id 10 \
  --out data/debug/marker_10.png
```

이 이미지를 화면에 띄우거나 종이에 출력해서 카메라에 보여줍니다.

같은 dictionary의 다른 ID도 만들 수 있습니다.

```bash
arv --config config/local.yaml generate-marker \
  --id 11 \
  --out data/debug/marker_11.png
```

생성한 PNG 자체가 검출되는지 먼저 확인할 수도 있습니다.

```bash
arv --config config/local.yaml detect-markers \
  --image data/debug/marker_10.png \
  --out data/debug/marker_10_detected.png
```

## 3. 카메라가 열리는지 확인

```bash
arv --config config/local.yaml capture-frame \
  --out data/debug/camera_frame.png
```

생성된 `data/debug/camera_frame.png`를 열어서 확인합니다.

확인할 것:

- 화면이 검정이 아닌지
- 해상도와 시야가 예상과 맞는지
- 마커가 너무 작거나 흐리지 않은지
- 조명 반사가 심하지 않은지

## 4. 캘리브레이션 없이 마커 ID 검출 확인

```bash
arv --config config/local.yaml detect-markers \
  --samples 5 \
  --out data/debug/detected_markers.png
```

실시간 창에서 확인하고 원본 샘플을 저장하려면:

```bash
arv --config config/local.yaml stream-markers \
  --target marker \
  --save-dir data/samples/raw_frames
```

조작:

- `SPACE`: 현재 원본 프레임 저장
- `q` 또는 `ESC`: 종료

저장되는 파일은 테두리/글자가 그려지지 않은 raw frame입니다.

출력 예:

```json
{
  "marker_dictionary": "DICT_4X4_250",
  "samples": 5,
  "detected_id_counts": {
    "10": 5,
    "11": 4
  },
  "last_frame_markers": [
    {
      "id": 10,
      "center_px": [420.3, 310.7],
      "approx_width_px": 145.2,
      "approx_height_px": 144.8
    }
  ],
  "debug_image": "data/debug/detected_markers.png"
}
```

의미:

- `detected_id_counts`: 여러 프레임 중 각 ID가 몇 번 잡혔는지
- `center_px`: 이미지 안에서 마커 중심 픽셀 위치
- `approx_width_px`: 이미지에서 마커가 몇 픽셀 정도 크기로 보이는지
- `debug_image`: 검출된 마커 테두리와 ID를 그린 이미지

## 5. 검출이 안 될 때 보는 순서

1. `marker.dictionary`가 생성한 마커와 같은지 확인합니다.
2. 마커가 너무 작으면 카메라에 더 가까이 가져갑니다.
3. 마커가 화면 가장자리에 있으면 중앙으로 옮깁니다.
4. 초점이 안 맞으면 카메라 초점을 조정합니다.
5. 반사가 심하면 조명 각도를 바꿉니다.
6. `preprocess.use_clahe`를 `true`로 바꿔봅니다.
7. 그래도 안 되면 `preprocess.sharpen`을 `true`로 바꿔봅니다.

처음부터 전처리 옵션을 여러 개 동시에 켜지 마세요. 하나씩 바꿔야 어떤 설정이 도움이 됐는지 알 수 있습니다.

## 6. 다음 단계

마커 ID 검출이 안정적으로 되면 그 다음에 진행합니다.

1. camera intrinsic calibration
2. hand-eye calibration
3. robot pre-coupling pose에서 `teach-profile`
4. `compute-once`로 delta 출력 확인
