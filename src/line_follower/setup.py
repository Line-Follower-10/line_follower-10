import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'line_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sanjaya',
    maintainer_email='email-anda@example.com',
    description='Line follower ROS 2 Humble: kamera, PID, simulasi Gazebo Classic',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'line_detector = line_follower.line_detector:main',
            'pid_controller = line_follower.pid_controller:main',
	    'ir_array_sim = line_follower.ir_array_sim:main',
            'ir_line_error = line_follower.ir_line_error:main',
            'generate_tracks = line_follower.track_generator:main',
            # Tahap hardware (ESP32 + IR); butuh file line_sensor_serial.py di paket ini:
            'line_sensor_serial = line_follower.line_sensor_serial:main',
        ],
    },
)
