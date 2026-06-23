from setuptools import find_packages, setup

package_name = 'v2x_can_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kiapi', # 사용자 계정명에 맞춤
    maintainer_email='kiapi@todo.todo',
    description='V2X CAN to ROS2 Publisher',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'v2x_node = v2x_can_interface.v2x_can_publisher:main'
        ],
    },
)
