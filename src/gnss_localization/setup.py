from setuptools import setup

package_name = 'gnss_localization'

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
    description='Convert NavSatFix messages into local ENU odometry and path.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'navsat_to_enu = gnss_localization.navsat_to_enu:main',
        ],
    },
)
