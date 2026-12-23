from setuptools import find_packages, setup
import os

package_name = 'interceptor_demo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), ['config/interceptor.yaml']),
        (os.path.join('share', package_name, 'launch'),
         ['launch/interceptor.launch.py']),
        (os.path.join('share', package_name, 'worlds'),
         ['worlds/interceptor.world']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alex',
    maintainer_email='alex@example.com',
    description='Демо камерного перехвата: HSV-детектор -> Калман -> PN -> offboard PX4',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'interceptor_detector = interceptor_demo.detector_node:main',
            'interceptor_seek = interceptor_demo.seek_node:main',
            'interceptor_radar_stub = interceptor_demo.radar_stub_node:main',
            'interceptor_target_mission = interceptor_demo.target_mission_node:main',
            'interceptor_trail = interceptor_demo.trail_node:main',
            'interceptor_lock_frame = interceptor_demo.lock_frame_node:main',
        ],
    },
)
