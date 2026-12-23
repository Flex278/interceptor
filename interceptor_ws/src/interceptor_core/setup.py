from setuptools import find_packages, setup

package_name = 'interceptor_core'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Alex',
    maintainer_email='alex@example.com',
    description='Математика перехвата без ROS: 3D-PN, трекеры, автомат, '
                'сенсоры, эпизод, Pk-sweep',
    license='MIT',
    tests_require=['unittest'],
    entry_points={
        'console_scripts': [
            'interceptor_pk_sweep = interceptor_core.sweep:main',
        ],
    },
)
