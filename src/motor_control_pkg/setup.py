from setuptools import find_packages, setup

package_name = 'motor_control_pkg'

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
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_control=motor_control_pkg.motor_controller:main',
            'fake_motor_control=motor_control_pkg.fake_motor_controller:main',
            'motor_control_imu=motor_control_pkg.motor_controller_imu:main',
            'motor_control_gps_imu=motor_control_pkg.motor_controller_gps_imu:main',
        ],
    },
)
