from setuptools import setup

package_name = 'aerial_fusion'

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
    maintainer='Naveen Balaji',
    maintainer_email='37117375+naveenbiitk@users.noreply.github.com',
    description='Fuse LiDAR odometry with aircraft velocity and GNSS, and reject failures.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fusion_node = aerial_fusion.fusion_node:main',
        ],
    },
)
