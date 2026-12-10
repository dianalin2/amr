from setuptools import find_packages, setup

package_name = 'py_amr_ttb'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['launch/py_ttb_turn.launch.py']),
        ('share/' + package_name, ['launch/py_joy_op.launch.py']),
        ('share/' + package_name, ['launch/py_autonomy.launch.py']),
        ('share/' + package_name, ['launch/py_pid.launch.py']),
        ('share/' + package_name, ['launch/py_fsm.launch.py']),
        ('share/' + package_name, ['launch/py_gtg.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_square.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_square1.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_circle.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_star.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_pid.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_avoid.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_competition.launch.py']),
        ('share/' + package_name, ['launch/py_gtg_followme.launch.py'])

    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ttb_turn = py_amr_ttb.ttb_turn:main',
            'joy_op = py_amr_ttb.joy_op:main',
            'autonomy = py_amr_ttb.autonomy:main',
            'pid = py_amr_ttb.pid:main',
            'fsm = py_amr_ttb.fsm:main',
            'gtg = py_amr_ttb.gtg:main',
            'gtg_square = py_amr_ttb.gtg_square:main',
            'gtg_square1 = py_amr_ttb.gtg_square1:main',
            'gtg_circle = py_amr_ttb.gtg_circle:main',
            'gtg_star = py_amr_ttb.gtg_star:main',
            'gtg_pid = py_amr_ttb.gtg_pid:main',
            'gtg_avoid = py_amr_ttb.gtg_avoid:main',
            'gtg_competition = py_amr_ttb.gtg_competition:main',
            'gtg_followme = py_amr_ttb.gtg_followme:main'
        ],
    },
)
