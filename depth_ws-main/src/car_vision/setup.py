from glob import glob
from setuptools import find_packages, setup


package_name = 'car_vision'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name, ['README.md']),
    ],
    install_requires=['setuptools', 'pyrealsense2'],
    zip_safe=True,
    maintainer='depth_ws team',
    maintainer_email='student@example.com',
    description=(
        '面向下视 RealSense D435 的深度凸起目标检测与 5×5 分区编码。'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'car_vision_node = car_vision.entrypoint:main',
        ],
    },
)
