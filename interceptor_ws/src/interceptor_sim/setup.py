from setuptools import find_packages, setup

package_name = 'interceptor_sim'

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
    description='Симуляторный слой: цель, радар, сикер-заглушка, целеуказание',
    license='MIT',
    entry_points={
        'console_scripts': [
            'target_mover = interceptor_sim.target_mover:main',
            'radar_node = interceptor_sim.radar_node:main',
            'seeker_stub = interceptor_sim.seeker_stub:main',
            'ground_cue_node = interceptor_sim.ground_cue_node:main',
        ],
    },
)
