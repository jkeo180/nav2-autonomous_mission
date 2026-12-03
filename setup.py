from setuptools import find_packages, setup

package_name = 'autonomous_mission'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jkeo180',
    maintainer_email='jkeo180@todo.todo',
    description='Custom autonomous waypoint survey mission for Nav2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'survey_patrol = autonomous_mission.survey_patrol:main',
            'reactive_patrol = autonomous_mission.reactive_patrol:main',
        ],
    },
)
