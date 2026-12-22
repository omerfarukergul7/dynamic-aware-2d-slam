from setuptools import setup

package_name = 'slam_eval'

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
        'Evaluation tools comparing raw-scan vs. dynamic-filtered-scan SLAM '
        'maps against ground truth.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'compare_maps = slam_eval.compare_maps:main',
        ],
    },
)
