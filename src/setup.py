import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'bspline_deskew'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Asyam Udaya Sani',
    maintainer_email='mcstufin716@gmail.com',
    description='Deskewing point cloud berbasis cumulative B-Spline SE(3) '
                'untuk rotating 2D LiDAR, skripsi FILKOM UB 2026.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'batch_test_node = bspline_deskew.batch_test_node:main',
            'bspline_deskew_node = bspline_deskew.bspline_deskew_node:main',
        ],
    },
)
