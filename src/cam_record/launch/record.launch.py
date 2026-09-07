#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""record.launch.py — cam_record 단일 런치 [cam_record]
════════════════════════════════════════════════════════════════════════════════
    ros2 launch cam_record record.launch.py

★카메라만 연결되어 있으면 이것 하나로 끝난다★ gold_ws 의 white1/camera_launch.py
가 하던 것 중 usb_cam 부분만 그대로 가져와, 신호등 인지 등 다른 자율주행 스택
없이 독립적으로 띄운다.

띄우는 것:
    usb_cam   V4L2 → /image_raw   (카메라는 ports.resolve_camera() 가 자동으로 고른다)
    v4l2-ctl  기동 2초 뒤 노출·게인 등을 ★장치 범위로 클램프해★ 재적용
    record    cam_record/recorder.py — /image_raw 를 mp4 로 저장(알고리즘은
              gold_ws 의 nxde/video.py 와 동일 — recorder.py 헤더 참고)

⚠️ ★카메라를 안 꽂은 채 띄우면 usb_cam 이 respawn 루프를 돈다★ 그래도 record
   노드는 죽지 않고 "프레임이 없다"는 경고만 반복한다 — 카메라를 꽂는 순간
   자동으로 이어 붙는다.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from cam_record import ports


#  카메라 해상도. 낮추면 그만큼 용량도 준다(원본 그대로 적는 것이 목적이라
#  기본은 최대 해상도로 둔다).
CAM_WIDTH, CAM_HEIGHT = 1920, 1080

#  usb_cam 기동 뒤 v4l2-ctl 을 다시 거는 시각 [s]. 드라이버가 노드 파라미터를
#  조용히 무시하는 경우가 있어(See3CAM 실측) 한 번 더 못 박는다.
V4L2_APPLY_DELAY_S = 2.0

RESPAWN_DELAY = 2.0
# 파이썬 stdout 버퍼링을 끄지 않으면 노드 로그가 뭉쳐서 늦게 나온다
NODE_ENV = {'PYTHONUNBUFFERED': '1',
            'RCUTILS_LOGGING_BUFFERED_STREAM': '0'}


def generate_launch_description():
    print("\n=====================================================")
    print(" 📷 카메라 확인")
    print("    ★내장 웹캠·적외선 노드는 후보에서 제외합니다★")
    print("    남은 후보는 실제로 열어 프레임을 봅니다(수 초 소요).")
    cam_dev = ports.resolve_camera(log=lambda m: print(f"    [CAM] {m}"))
    cam_format = ports.resolve_camera_format(
        cam_dev, CAM_WIDTH, CAM_HEIGHT, log=lambda m: print(f"    [CAM] {m}"))
    print("=====================================================\n")

    video_device = LaunchConfiguration('video_device')
    cam_exposure = LaunchConfiguration('cam_exposure')

    args = [
        DeclareLaunchArgument(
            'video_device', default_value=cam_dev,
            description='카메라 V4L2 경로 override. 기본값은 ports.resolve_camera() 가 '
                        '실제로 열어 프레임을 확인한 장치다(내장·적외선 노드는 제외)'),
        DeclareLaunchArgument(
            'cam_exposure', default_value='120',
            description='노출(exposure_time_absolute). 장치가 보고하는 범위로 클램프된다'),
        DeclareLaunchArgument(
            'fps', default_value='0.0',
            description='recorder 의 fps. 0 = 실측(권장). 명시하면 실측 없이 첫 프레임부터 '
                        '적는다 — recorder.py 헤더 참고'),
        DeclareLaunchArgument(
            'scale', default_value='1.0',
            description='저장 해상도 배율. 1.0 = 원본 그대로, 0.5 면 용량 약 1/4'),
        DeclareLaunchArgument(
            'codec', default_value='mp4v',
            description='mp4v(기본,.mp4) / MJPG(.avi, 잘림 내성) / XVID(.avi) / avc1(.mp4)'),
        DeclareLaunchArgument(
            'prefix', default_value='cam',
            description='저장 파일 이름 앞머리'),
        DeclareLaunchArgument(
            'output_dir', default_value='',
            description='저장 폴더. 비우면 cam_record 패키지 루트의 video/'),
        DeclareLaunchArgument(
            'web_copy', default_value='true',
            description='녹화가 끝나면 <이름>__web.mp4 (H.264) 를 하나 더 만든다 — '
                        '보정 스튜디오(브라우저)는 mp4v 를 못 열기 때문이다. '
                        '원본은 그대로 두고 시험이 쓴다'),
    ]

    # ── usb_cam → /image_raw ──
    #   white1/camera_launch.py 의 usb_cam 파라미터와 동일 — 카메라 원본 화질에
    #   직접 영향을 주므로 그대로 가져온다.
    usb_cam = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        additional_env=NODE_ENV,
        respawn=True,
        respawn_delay=RESPAWN_DELAY,
        parameters=[{
            'video_device': video_device,
            'framerate': 30.0,
            'image_width': CAM_WIDTH,
            'image_height': CAM_HEIGHT,
            'pixel_format': cam_format,
            'camera_name': 'narrow_stereo',
            'io_method': 'mmap',
            'brightness': 0,
            'contrast': 128,
            'saturation': 60,
            'sharpness': 64,
            'gain': 10,
            'auto_exposure': False,
            'exposure': cam_exposure,
            # image_transport 부가 플러그인 비활성화 — raw 만 남긴다.
            'image_raw.enable_pub_plugins': ['image_transport/raw'],
        }],
    )

    # ── 기동 2초 뒤 v4l2-ctl 재적용 ──
    #   ※ respawn 대상이 아니다 — 카메라가 respawn 되면 이 설정은 다시 적용되지 않는다.
    #     노출이 이상하면 아래 명령을 손으로 한 번 더 돌리면 된다.
    #   값을 그대로 넣지 않고 ★장치가 보고하는 범위로 클램프★ 한다. 카메라마다
    #   지원 범위가 달라, 넘는 값을 그대로 주면 드라이버가 조용히 최대값으로 깎는다.
    usb_cam_ctrl = TimerAction(
        period=V4L2_APPLY_DELAY_S,
        actions=[
            ExecuteProcess(
                cmd=[
                    'bash', '-c',
                    (
                        'setc() { '
                        '  local c="$1" want="$2" line mn mx v; '
                        '  line=$(v4l2-ctl -d "$DEV" --list-ctrls 2>/dev/null'
                        ' | awk -v c="$c" \'$1==c\'); '
                        '  [ -z "$line" ] && { echo "  [v4l2] $c: 미지원(스킵)"; return 0; }; '
                        '  mn=$(echo "$line" | grep -oE "min=-?[0-9]+" | cut -d= -f2); '
                        '  mx=$(echo "$line" | grep -oE "max=-?[0-9]+" | cut -d= -f2); '
                        '  v="$want"; '
                        '  [ -n "$mn" ] && [ "$v" -lt "$mn" ] && v="$mn"; '
                        '  [ -n "$mx" ] && [ "$v" -gt "$mx" ] && v="$mx"; '
                        '  v4l2-ctl -d "$DEV" --set-ctrl=$c=$v 2>/dev/null; '
                        '  if [ "$v" != "$want" ]; then '
                        '    echo "  [v4l2] $c: $want -> $v (범위 $mn~$mx 로 클램프)"; '
                        '  else echo "  [v4l2] $c: $v"; fi; '
                        '}; '
                        'echo "[v4l2-ctl] applying camera controls on $DEV"; '
                        'setc auto_exposure 1; '
                        'setc exposure_time_absolute "$EXPOSURE"; '
                        'setc gain 10; '
                        'setc saturation 60; '
                        'setc brightness 0; '
                        'setc contrast 128; '
                        'setc sharpness 64'
                    )
                ],
                additional_env={'DEV': video_device, 'EXPOSURE': cam_exposure},
                output='screen',
            )
        ],
    )

    record = Node(
        package='cam_record',
        executable='record',
        name='cam_record_node',
        output='screen',
        additional_env=NODE_ENV,
        parameters=[{
            'image_topic': '/image_raw',
            'fps':         LaunchConfiguration('fps'),
            'scale':       LaunchConfiguration('scale'),
            'codec':       LaunchConfiguration('codec'),
            'prefix':      LaunchConfiguration('prefix'),
            'output_dir':  LaunchConfiguration('output_dir'),
            'web_copy':    ParameterValue(LaunchConfiguration('web_copy'),
                                          value_type=bool),
        }],
    )

    return LaunchDescription(args + [usb_cam, usb_cam_ctrl, record])
