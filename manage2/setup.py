from setuptools import find_packages, setup

package_name = 'manage2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    # Python 패키지 안에 Python 이외 데이터(설정/하위 디렉토리)도 함께 install 되도록.
    # `colcon build --symlink-install` 모드에선 source 트리를 그대로 쓰지만,
    # 일반 install 모드에서도 config / codi_code / src / 설명 폴더가 보존되게 한다.
    package_data={
        'manage2': [
            'config/*',
            'codi_code/*.py',
            'src/*.py',
            'src/process/*.py',
            'src/sample1/*.py',
            '설명/*',
            '설명/**/*',
        ],
    },
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='han3',
    maintainer_email='hansemun1@gmail.com',
    description='Cobot M0609 manage2 — 티칭/저장 + 자동공정 + 조이스틱 + 좌표뷰어 + 그리퍼(RG2 Modbus)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # ── 통합 UI (가장 자주 쓰는 진입점) ────────────────────────────
            'manage_view      = manage2._entrypoints:view',
            'manage_view2     = manage2._entrypoints:view2',
            # ── 개별 탭/도구 ────────────────────────────────────────────
            'manage_rename    = manage2._entrypoints:rename',
            'manage_renamed2  = manage2._entrypoints:renamed2',
            'manage_controll  = manage2._entrypoints:controll',   # 호환 alias (Manage_rename 으로 매핑)
            'manage_jog       = manage2._entrypoints:jog',
            'manage_jog_stt   = manage2._entrypoints:jog_stt',
            'manage_jog_kivy  = manage2._entrypoints:jog_kivy',
            'manage_save      = manage2._entrypoints:save',
            'manage_3dview    = manage2._entrypoints:threed',
            'manage_order     = manage2._entrypoints:order',
            # ── 좌표 뷰어 / 시퀀스 런처 ─────────────────────────────────
            'codi123          = manage2._entrypoints:codi123',
            'codi_all         = manage2._entrypoints:codi_all',
            'codi_launcher    = manage2._entrypoints:codi_launcher',
            # ── 그리퍼 단독 도구 ────────────────────────────────────────
            'gripper_open     = manage2._entrypoints:gripper',
            'gripper_test     = manage2._entrypoints:gripper_test',
        ],
    },
)
