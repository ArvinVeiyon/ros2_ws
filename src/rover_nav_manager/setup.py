from setuptools import find_packages, setup

package_name = 'rover_nav_manager'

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
    maintainer='roz',
    maintainer_email='htoniv1987@gmail.com',
    description='Unified AutoNav command family (goto / mission / cancel / plan) on a saved map',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['nav_manager = rover_nav_manager.node:main']},
)
