# Developer Notes

## 왜 첨부 예제 코드를 그대로 쓰지 않았나

첨부 예제는 CoppeliaSim에서 큰 흐름을 보여주는 데는 좋지만, 실제 로봇 정밀 제어에 그대로 쓰기에는 위험한 부분이 있습니다.

- 픽셀 좌표에 임의 depth `z = 1.0`을 넣어 로봇 좌표로 변환합니다.
- `calibrateHandEye`에 넣을 robot pose와 camera pose 수집 절차가 생략되어 있습니다.
- marker pose와 TCP delta 계산이 분리되어 있지 않습니다.
- 성공/실패/1회 이동 제한 보정 같은 PLC 응답 상태가 없습니다.

그래서 이 패키지는 책임별 디렉토리로 분리했습니다.

- `app/`: 사용자가 실행하는 CLI 진입점
- `core/`: 설정, 저장, 좌표 변환, delta 판단 로직
- `vision/`: USB/RTSP/image 입력, marker/ChArUco 검출, 영상 전처리
- `calibration/`: camera intrinsic calibration, hand-eye calibration
- `network/`: PLC scale, 응답 필드, 앞으로 붙일 통신 모듈

## 초보 개발자 기준 디버깅 순서

1. `capture-frame`으로 카메라가 실제로 열리는지 확인합니다.
2. `camera-calibrate`가 되는지 확인합니다.
3. identity hand-eye로 책상 위에서 marker detection만 확인합니다.
4. `teach-profile`로 profile이 저장되는지 확인합니다.
5. marker를 조금 움직이고 `compute-once`의 delta 방향이 상식과 맞는지 봅니다.
6. 실제 hand-eye calibration 후 다시 delta 방향을 확인합니다.
