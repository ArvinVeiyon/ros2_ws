from setuptools import find_packages, setup

package_name = 'ground_hazard'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/ground_hazard.yaml']),
        ('share/' + package_name + '/launch', ['launch/ground_hazard.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vind',
    maintainer_email='vind@todo.todo',
    description='Ground hazards from the depth cloud, remembered in odom',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'ground_hazard_node = ground_hazard.ground_hazard_node:main',
        ],
    },
)
