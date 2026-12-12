from setuptools import find_packages, setup

package_name = 'paving_scraper'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C-1',
    maintainer_email='team@example.com',
    description='C-1 스크래퍼 평탄화 동작 (P2 flatten 시제품)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'scraper_stroke = paving_scraper.scraper_stroke:main',
        ],
    },
)
