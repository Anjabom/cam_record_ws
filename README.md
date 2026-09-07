# cam_record

카메라만 연결되어 있으면 다른 스택 없이 `usb_cam` 을 자동으로 띄우고
`/image_raw` **원본을 그대로** mp4 로 녹화하는 독립 ROS 2 도구.

- 카메라 장치(`/dev/video*`)를 **자동으로 찾는다** — 내장 웹캠·적외선 노드는 후보에서 제외하고,
  남은 후보는 실제로 열어 프레임을 확인한 뒤 고른다.
- 프레임에 **어떤 처리도 하지 않는다** — 왜곡보정·오버레이·리사이즈 없이 카메라가 준 그림 그대로 적는다.
- 재생 속도가 맞도록 **fps 를 실측**해서 파일을 연다.
- 남은 디스크가 500MB 밑으로 내려가면 **스스로 녹화를 정상 종료**한다(파일이 깨지지 않는다).

## 환경

Ubuntu 22.04 / ROS 2 Humble / Python 3.10 에서 개발·검증했다.
`ports.py` 의 장치 탐지는 sysfs·v4l2 를 직접 읽으므로 **Linux 전용**이다.

## 설치

```bash
# 의존 패키지
sudo apt install ros-humble-usb-cam ros-humble-cv-bridge python3-opencv v4l-utils

# 빌드
cd ~/cam_record_ws
colcon build --packages-select cam_record
source install/setup.bash
```

## 사용법

```bash
# 권장 — usb_cam 까지 함께 띄운다. 카메라만 꽂혀 있으면 이것 하나로 끝난다
ros2 launch cam_record record.launch.py

# usb_cam 이 이미 떠 있을 때만
ros2 run cam_record record
```

`Ctrl-C` 로 종료하면 파일이 정상적으로 닫힌다.
저장 위치는 기본이 `src/cam_record/video/`, 파일 이름은 `cam-20260827_174233.mp4` 형식이다.

**파일은 ★두 개★ 나온다** (2026-09-07):

| 파일 | 코덱 | 누가 쓰나 |
|---|---|---|
| `cam-<시각>.mp4` | `mp4v` (기본) | **시험**(`cam_testbed` · OpenCV). 녹화한 그대로다 |
| `cam-<시각>__web.mp4` | H.264 | **카메라 보정 스튜디오**(브라우저) |

브라우저는 `mp4v`(MPEG-4 Part 2)를 **한 장도 열지 못한다** — mp4 안에서 받아 주는 것은
H.264·AV1 뿐이다(★용량과 무관하다★: 3.5MB 짜리도 2.2GB 짜리도 똑같이 안 열린다).
그렇다고 원본을 H.264 로 바꾸면 시험이 재는 대상이 달라지므로, 둘 다 남긴다.

사본은 **녹화가 끝난 뒤** 백그라운드에서 만든다(녹화 중에 인코딩을 하나 더 돌리면
그만큼 프레임을 버린다 — 구독이 `depth=1 · BEST_EFFORT` 다). GPU(NVENC)가 있으면
실시간의 14배라 10분짜리가 40초쯤 걸린다. 진행·오류는 `<이름>__web.log` 에 남는다.
끄려면 `web_copy:=false`.

> ⚠️ `kill -9` 나 전원 차단으로 죽으면 mp4 는 살릴 수 없다(색인을 닫을 때 쓰기 때문).
> 그런 상황이 걱정되면 `codec:=MJPG` 로 두면 `.avi` 로 적히고 잘려도 앞부분은 대개 살아남는다.

## 런치 인자

| 인자 | 기본값 | 설명 |
| --- | --- | --- |
| `video_device` | 자동 탐지 | 카메라 V4L2 경로 override |
| `cam_exposure` | `120` | 노출. 장치가 보고하는 범위로 클램프된다 |
| `fps` | `0.0` | `0` = 실측(권장). 명시하면 실측을 건너뛰고 첫 프레임부터 적는다 |
| `scale` | `1.0` | 저장 해상도 배율. `0.5` 면 용량 약 1/4 |
| `codec` | `mp4v` | `mp4v`·`avc1`(.mp4) / `MJPG`·`XVID`(.avi) |
| `prefix` | `cam` | 저장 파일 이름 앞머리 |
| `web_copy` | `true` | 녹화 후 `<이름>__web.mp4`(H.264)를 하나 더 만든다 — 보정 스튜디오용 |
| `output_dir` | (비움) | 저장 폴더. 비우면 패키지 루트의 `video/` |

```bash
# 예: 절반 해상도로, fps 고정, 다른 폴더에
ros2 launch cam_record record.launch.py scale:=0.5 fps:=30 output_dir:=/data/runs
```

## 구성

| 파일 | 하는 일 |
| --- | --- |
| [`launch/record.launch.py`](src/cam_record/launch/record.launch.py) | `usb_cam` + `v4l2-ctl` 재적용 + `record` 노드를 함께 띄운다 |
| [`cam_record/recorder.py`](src/cam_record/cam_record/recorder.py) | `/image_raw` 구독 → fps 실측 → `VideoWriter` 로 저장, 디스크 감시·안전 종료 |
| [`cam_record/ports.py`](src/cam_record/cam_record/ports.py) | 카메라 장치·픽셀 포맷 자동 탐지 |

각 파일 헤더 주석에 **왜 그렇게 했는지**(실측 근거 포함)가 자세히 적혀 있다.

## 알아둘 것

- **`/dev/video*` 를 직접 열지 않고 토픽을 구독한다.** V4L2 장치는 두 번 열 수 없어서,
  `usb_cam` 이 스트리밍 중인 장치를 이 노드가 또 열면 실패한다.
- **카메라를 안 꽂은 채 띄우면** `usb_cam` 이 respawn 루프를 돈다. 그래도 `record` 노드는 죽지 않고
  경고만 반복하다가, 카메라를 꽂는 순간 자동으로 이어 붙는다.
- **`fps:=0`(기본) 이면 처음 약 1초는 파일에 들어가지 않는다** — 실측하는 동안 아직 파일을 열지 못했기 때문이다.
  시작 순간이 중요하면 `fps:=30` 처럼 명시한다.
- **내장 웹캠은 절대 자동으로 고르지 않는다.** 외부 카메라를 못 찾으면 `video_device:=` 로 직접 지정하거나,
  `EXTERNAL_CAM_VIDPID` 화이트리스트 / `CAM_NAME_HINT` 환경변수를 쓴다.

## 출처

녹화 알고리즘은 `gold_ws` 의 `nxde/video.py`, 카메라 자동 탐지는 `white1/ports.py` 에서
카메라 관련 부분만 **알고리즘 변경 없이 그대로** 이식했다.

## 라이선스

[Apache-2.0](LICENSE)
