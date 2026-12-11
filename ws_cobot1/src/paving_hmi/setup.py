from setuptools import find_packages, setup

package_name = 'paving_hmi'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='user@example.com',
    description='M0609 paving block HMI',
    license='MIT',
    entry_points={
        'console_scripts': [
            'paving_hmi = paving_hmi.hmi_main:main',
            'paving_task_sim = paving_hmi.task_sim:main',
            'paving_db_logger = paving_hmi.db_logger:main',
            'paving_web = paving_hmi.web_dashboard:main',
        ],
    },
)
