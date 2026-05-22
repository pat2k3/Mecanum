from setuptools import setup

package_name = 'mecanum_bot_imu'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rcbk',
    maintainer_email='rcbk@example.com',
    description='MPU6050 IMU driver for mecanum robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mpu6050_node = mecanum_bot_imu.mpu6050_node:main',
        ],
    },
)
