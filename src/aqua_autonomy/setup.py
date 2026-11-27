from glob import glob

from setuptools import find_packages, setup

package_name = 'aqua_autonomy'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['dashboard.html']},
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='AQUA-SENTINEL',
    maintainer_email='dev@aqua-sentinel.local',
    description='Basic autonomy: SLAM exploration, hazard risk + decisions, missions, reports, dashboard',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'explorer = aqua_autonomy.explorer:main',
        'mission_control = aqua_autonomy.mission_control:main',
        'dashboard = aqua_autonomy.dashboard:main',
    ]},
)
