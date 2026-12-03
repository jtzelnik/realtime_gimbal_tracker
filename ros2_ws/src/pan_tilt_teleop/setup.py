from setuptools import find_packages, setup

package_name = 'pan_tilt_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robot maintainer',
    maintainer_email='maintainer@example.com',
    description='ROS 2 GUI sliders for the STS3250 yaw and pitch controller',
    license='LicenseRef-Project-Source',
    entry_points={
        'console_scripts': ['sliders = pan_tilt_teleop.sliders:main'],
    },
)
