from setuptools import find_packages, setup

package_name = 'pan_tilt_tools'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robot maintainer',
    maintainer_email='maintainer@example.com',
    description='Startup homing + slider GUI for the STS3250 pan/tilt',
    license='Apache-2.0 AND LicenseRef-Project-Source',
    entry_points={
        'console_scripts': [
            # ros2 run pan_tilt_tools <name>; usually started by pan_tilt_bringup's launch files
            'homing = pan_tilt_tools.homing:main',
            'sliders = pan_tilt_tools.sliders:main',
        ],
    },
)
