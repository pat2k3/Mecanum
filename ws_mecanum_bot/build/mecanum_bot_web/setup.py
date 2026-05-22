import os
from setuptools import find_packages, setup

package_name = 'mecanum_bot_web'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Copy file HTML
        (os.path.join('share', package_name, 'templates'), 
            ['mecanum_bot_web/templates/index.html']),
        # Copy toàn bộ ảnh trong folder static
        (os.path.join('share', package_name, 'static'), 
            [
                'mecanum_bot_web/static/logo.png', 
                'mecanum_bot_web/static/car.png',
                'mecanum_bot_web/static/qr.png'
            ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rcbk',
    maintainer_email='rcbk@todo.todo',
    description='Web server for Mecanum bot tracking',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'web_server = mecanum_bot_web.web_node:main',
        ],
    },
)
