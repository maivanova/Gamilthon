from setuptools import setup

package_name = 'hj_turtlebot'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='PMP controller for TurtleBot3',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pmp_controller = hj_turtlebot.pmp_controller:main',
        ],
    },
)
