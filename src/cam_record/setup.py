import os
from glob import glob

from setuptools import setup

package_name = 'cam_record'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='windo',
    maintainer_email='test@test.com',
    description='카메라만 연결하면 usb_cam + /image_raw 원본 녹화가 자동으로 도는 독립 도구',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # usb_cam 이 이미 떠 있을 때 단독으로도 쓸 수 있다.
            #   ros2 run cam_record record
            # 주 사용법은 launch (usb_cam 자동 기동까지 함께):
            #   ros2 launch cam_record record.launch.py
            'record = cam_record.recorder:main',
        ],
    },
)
