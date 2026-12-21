from setuptools import find_packages, setup

package_name = 'rover_preview'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='roz',
    maintainer_email='htoniv1987@gmail.com',
    description='Motion-free AutoNav route preview (core checks)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'projection_node = rover_preview.projection_node:main',
            'preview_request = rover_preview.preview_request:main',
        ],
    },
)
