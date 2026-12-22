from setuptools import setup

package_name = 'dynamic_scan_filter'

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
    maintainer='omerfarukergul7',
    maintainer_email='omerfarukergul7@users.noreply.github.com',
    description=(
        'Fuses camera person detections with LiDAR scans to remove dynamic '
        'returns before SLAM.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fusion_node = dynamic_scan_filter.fusion_node:main',
        ],
    },
)
