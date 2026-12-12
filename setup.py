from glob import glob
from setuptools import setup

pacote = 'robo_tf'

setup(
    name=pacote,
    version='1.0.0',
    packages=[pacote],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pacote]),
        ('share/' + pacote, ['package.xml']),
        ('share/' + pacote + '/launch', glob('launch/*.py')),
        ('share/' + pacote + '/config', glob('config/*.yaml')),
        ('share/' + pacote + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Lucas Tateishi',
    description='Trabalho Final de Projetos Robóticos (UFSJ)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tf_sonares = robo_tf.tf_sonares:main',
            'pontos_sonar = robo_tf.pontos_sonar:main',
            'trajetoria = robo_tf.trajetoria:main',
        ],
    },
)
