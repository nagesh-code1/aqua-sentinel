from setuptools import find_packages, setup

package_name = 'aqua_sensors'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AQUA-SENTINEL',
    maintainer_email='dev@aqua-sentinel.local',
    description='Simulated gas / water / environment / battery / sonar sensors',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'env_sensor_sim = aqua_sensors.env_sensor_sim:main',
            'sonar_node = aqua_sensors.sonar_node:main',
            'battery_sim = aqua_sensors.battery_sim:main',
        ],
    },
)
