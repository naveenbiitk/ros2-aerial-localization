from setuptools import setup

package_name = 'bno08x_driver'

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
    description='ROS 2 driver for BNO08x IMUs over I2C.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bno08x_node = bno08x_driver.bno08x_node:main',
        ],
    },
)
