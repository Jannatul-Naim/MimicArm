from setuptools import setup

package_name = 'robomimic_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoboMimic team',
    maintainer_email='robomimic@example.com',
    description='RoboMimic motion mapping and mode management.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motion_mapper = robomimic_control.motion_mapper:main',
            'mode_manager = robomimic_control.mode_manager:main',
        ],
    },
)
