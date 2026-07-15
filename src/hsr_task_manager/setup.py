from setuptools import find_packages, setup

package_name = 'hsr_task_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='su-laptop-22',
    maintainer_email='yoshihashi0655m@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'task_state_machine = hsr_task_manager.task_state_machine:main',
            'whisper_client = hsr_task_manager.whisper_client:main',
            'hsr_bring_me_controller = hsr_task_manager.hsr_bring_me_controller:main',          
        ],
    },
)
