from setuptools import find_packages, setup

package_name = 'interceptor_guidance'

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
    description='Нода наведения 50 Гц (3D-PN + автомат) с бэкендами MAVROS/PX4',
    license='MIT',
    entry_points={
        'console_scripts': [
            'guidance_node = interceptor_guidance.guidance_node:main',
        ],
    },
)
