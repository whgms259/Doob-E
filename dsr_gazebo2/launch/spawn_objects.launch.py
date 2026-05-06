# v1.10 | 2026.05.06 18:45 | name_seed 파라미터 추가 — 가제보 켜둔 채 추가 spawn 가능 (이름 중복 회피)
#
#  DooB-E — spawn_objects.launch.py
#  Spawns bolt / nut objects randomly within messy_place region.
#  (공구 SDF 정의는 포함되어 있으나 spawn 로직은 미적용)
#
#  messy_place: bottom-left (0.250, -0.100), top-right (0.600, 0.200), center (0.425, 0.050) m
#  spawn range x: [0.285, 0.565], y: [-0.060, 0.160] (35mm / 40mm margin from edge)
#
#  Target classes:
#    Bolt × 3 : red / green / blue  (shape fixed)
#    Nut  × 9 : (red/green/blue) × (hexagon/square/cross)
#
#  Launch arguments:
#    num_bolts      (default 3)    — number of bolt instances
#    num_nuts       (default 3)    — number of nut instances
#    min_separation (default 0.06) — minimum distance between object centers (m)
#    world          (default doobe) — Ignition Gazebo world name
#
#  Usage:
#    ros2 launch dsr_gazebo2 spawn_objects.launch.py num_bolts:=3 num_nuts:=3
#

import os
import random
import math
import tempfile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


MESSY_PLACE_CENTER_X = 0.425
MESSY_PLACE_CENTER_Y = 0.050
MESSY_PLACE_HALF_W   = 0.140   # keep 35mm margin from 175mm half-width
MESSY_PLACE_HALF_H   = 0.110   # keep 40mm margin from 150mm half-height

SPAWN_Z_BOLT = 0.05
SPAWN_Z_NUT  = 0.04
SPAWN_Z_TOOL = 0.05

COLORS = {
    'red':   (0.90, 0.10, 0.10),
    'green': (0.10, 0.75, 0.15),
    'blue':  (0.10, 0.30, 0.90),
}
COLOR_NAMES = list(COLORS.keys())

NUT_SHAPES = ['hexagon', 'square', 'cross']
TOOL_TYPES  = ['screwdriver', 'hammer', 'knife', 'wrench', 'pliers']

FRICTION_MU = 30.0

# Robot model name spawned in Gazebo (matches '-name' arg in dsr_gazebo.launch.py)
ROBOT_MODEL_NAME = 'm0609'
ROBOT_ATTACH_LINK = 'attach_link'


def _detachable_joint_plugin(instance_name: str) -> str:
    """DetachableJoint plugin block embedded in each spawnable object.

    parent_link is the object's own 'link'. When attach_topic receives Empty,
    Gazebo creates a fixed joint to (ROBOT_MODEL_NAME, ROBOT_ATTACH_LINK).
    Plugin loads in detached state (no auto-attach).
    """
    return f"""
    <plugin filename="ignition-gazebo-detachable-joint-system"
            name="ignition::gazebo::systems::DetachableJoint">
      <parent_link>link</parent_link>
      <child_model>{ROBOT_MODEL_NAME}</child_model>
      <child_link>{ROBOT_ATTACH_LINK}</child_link>
      <attach_topic>/gz/attach/{instance_name}</attach_topic>
      <detach_topic>/gz/detach/{instance_name}</detach_topic>
      <output_topic>/gz/joint_state/{instance_name}</output_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>"""

_FRICTION_BLOCK = lambda: f"""
          <friction>
            <ode>
              <mu>{FRICTION_MU}</mu>
              <mu2>{FRICTION_MU}</mu2>
              <slip1>0.0</slip1>
              <slip2>0.0</slip2>
            </ode>
          </friction>
          <contact>
            <ode>
              <kp>5e5</kp><kd>100</kd>
              <max_vel>0.02</max_vel>
              <min_depth>0.001</min_depth>
            </ode>
          </contact>"""


def _bolt_sdf(color_name: str, instance_name: str) -> str:
    r, g, b = COLORS[color_name]
    rs, gs, bs = r * 0.75, g * 0.75, b * 0.75
    bolt_surf = f"""
          <friction>
            <ode>
              <mu>50.0</mu>
              <mu2>50.0</mu2>
              <slip1>0.0</slip1>
              <slip2>0.0</slip2>
            </ode>
          </friction>
          <bounce>
            <restitution_coefficient>0.1</restitution_coefficient>
            <threshold>0.5</threshold>
          </bounce>
          <contact>
            <ode>
              <kp>5e5</kp><kd>800</kd>
              <max_vel>0.01</max_vel>
              <min_depth>0.001</min_depth>
            </ode>
          </contact>"""
    return f"""<?xml version="1.0"?>
<sdf version="1.7">
  <model name="{instance_name}">
    <static>false</static>{_detachable_joint_plugin(instance_name)}
    <link name="link">
      <inertial>
        <pose>0 0 0.0285 0 0 0</pose>
        <mass>0.045</mass>
        <inertia>
          <ixx>2.8e-5</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>2.8e-5</iyy><iyz>0</iyz>
          <izz>6.5e-6</izz>
        </inertia>
      </inertial>
      <velocity_decay>
        <linear>0.05</linear>
        <angular>5.0</angular>
      </velocity_decay>
      <collision name="shaft_col">
        <pose>0 0 0.0215 0 0 0</pose>
        <geometry><cylinder><radius>0.010</radius><length>0.043</length></cylinder></geometry>
        <surface>{bolt_surf}</surface>
      </collision>
      <visual name="shaft_vis">
        <pose>0 0 0.0215 0 0 0</pose>
        <geometry><cylinder><radius>0.010</radius><length>0.043</length></cylinder></geometry>
        <material>
          <ambient>{rs:.3f} {gs:.3f} {bs:.3f} 1</ambient>
          <diffuse>{rs:.3f} {gs:.3f} {bs:.3f} 1</diffuse>
          <specular>0.4 0.4 0.4 1</specular>
        </material>
      </visual>
      <!-- Head: box 40×40×14mm (square head prevents rolling) -->
      <collision name="head_col">
        <pose>0 0 0.050 0 0 0</pose>
        <geometry><box><size>0.040 0.040 0.014</size></box></geometry>
        <surface>{bolt_surf}</surface>
      </collision>
      <visual name="head_vis">
        <pose>0 0 0.050 0 0 0</pose>
        <geometry><box><size>0.040 0.040 0.014</size></box></geometry>
        <material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
          <specular>0.5 0.5 0.5 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def _nut_sdf(color_name: str, shape: str, instance_name: str) -> str:
    """shape: 'hexagon' | 'square' | 'cross'"""
    r, g, b = COLORS[color_name]
    mat = f"""<material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
          <specular>0.5 0.5 0.5 1</specular>
        </material>"""
    surf = f"<surface>{_FRICTION_BLOCK()}</surface>"

    if shape == 'hexagon':
        # cylinder approximation for hexagon nut
        col = f"""<collision name="col">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><cylinder><radius>0.0215</radius><length>0.013</length></cylinder></geometry>
        {surf}
      </collision>"""
        vis = f"""<visual name="vis">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><cylinder><radius>0.0215</radius><length>0.013</length></cylinder></geometry>
        {mat}
      </visual>"""

    elif shape == 'square':
        col = f"""<collision name="col">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><box><size>0.043 0.043 0.013</size></box></geometry>
        {surf}
      </collision>"""
        vis = f"""<visual name="vis">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><box><size>0.043 0.043 0.013</size></box></geometry>
        {mat}
      </visual>"""

    else:  # cross
        # collision: cylinder (physics stability)
        col = f"""<collision name="col">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><cylinder><radius>0.0215</radius><length>0.013</length></cylinder></geometry>
        {surf}
      </collision>"""
        # visual: two perpendicular boxes forming a cross
        vis = f"""<visual name="bar_h">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><box><size>0.043 0.015 0.013</size></box></geometry>
        {mat}
      </visual>
      <visual name="bar_v">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><box><size>0.015 0.043 0.013</size></box></geometry>
        {mat}
      </visual>"""

    return f"""<?xml version="1.0"?>
<sdf version="1.7">
  <model name="{instance_name}">
    <static>false</static>{_detachable_joint_plugin(instance_name)}
    <link name="link">
      <inertial>
        <pose>0 0 0.0065 0 0 0</pose>
        <mass>0.030</mass>
        <inertia>
          <ixx>5.5e-6</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>5.5e-6</iyy><iyz>0</iyz>
          <izz>6.9e-6</izz>
        </inertia>
      </inertial>
      {col}
      {vis}
    </link>
  </model>
</sdf>"""


def _tool_sdf(tool_type: str, instance_name: str) -> str:
    """Simplified primitive-based tool models. All tools are gray/metallic."""
    surf = f"<surface>{_FRICTION_BLOCK()}</surface>"

    if tool_type == 'screwdriver':
        # handle (dark gray cylinder) + shaft (silver thin cylinder)
        # laid on side → spawn with roll=90°, total length ~160mm
        body = f"""
      <collision name="handle_col">
        <pose>-0.040 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.080</length></cylinder></geometry>
        {surf}
      </collision>
      <visual name="handle_vis">
        <pose>-0.040 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.080</length></cylinder></geometry>
        <material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material>
      </visual>
      <collision name="shaft_col">
        <pose>0.040 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.004</radius><length>0.080</length></cylinder></geometry>
        {surf}
      </collision>
      <visual name="shaft_vis">
        <pose>0.040 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.004</radius><length>0.080</length></cylinder></geometry>
        <material><ambient>0.75 0.75 0.75 1</ambient><diffuse>0.75 0.75 0.75 1</diffuse></material>
      </visual>"""

    elif tool_type == 'hammer':
        # handle (dark cylinder) + head (dark box)
        body = f"""
      <collision name="handle_col">
        <pose>-0.050 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.010</radius><length>0.160</length></cylinder></geometry>
        {surf}
      </collision>
      <visual name="handle_vis">
        <pose>-0.050 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.010</radius><length>0.160</length></cylinder></geometry>
        <material><ambient>0.35 0.18 0.05 1</ambient><diffuse>0.35 0.18 0.05 1</diffuse></material>
      </visual>
      <collision name="head_col">
        <pose>0.060 0 0 0 0 0</pose>
        <geometry><box><size>0.060 0.025 0.025</size></box></geometry>
        {surf}
      </collision>
      <visual name="head_vis">
        <pose>0.060 0 0 0 0 0</pose>
        <geometry><box><size>0.060 0.025 0.025</size></box></geometry>
        <material><ambient>0.20 0.20 0.20 1</ambient><diffuse>0.20 0.20 0.20 1</diffuse></material>
      </visual>"""

    elif tool_type == 'knife':
        # flat blade + handle (two boxes, lying flat)
        body = f"""
      <collision name="blade_col">
        <pose>0.065 0 0 0 0 0</pose>
        <geometry><box><size>0.130 0.020 0.004</size></box></geometry>
        {surf}
      </collision>
      <visual name="blade_vis">
        <pose>0.065 0 0 0 0 0</pose>
        <geometry><box><size>0.130 0.020 0.004</size></box></geometry>
        <material><ambient>0.80 0.80 0.80 1</ambient><diffuse>0.80 0.80 0.80 1</diffuse></material>
      </visual>
      <collision name="handle_col">
        <pose>-0.040 0 0 0 0 0</pose>
        <geometry><box><size>0.080 0.025 0.012</size></box></geometry>
        {surf}
      </collision>
      <visual name="handle_vis">
        <pose>-0.040 0 0 0 0 0</pose>
        <geometry><box><size>0.080 0.025 0.012</size></box></geometry>
        <material><ambient>0.20 0.20 0.20 1</ambient><diffuse>0.20 0.20 0.20 1</diffuse></material>
      </visual>"""

    elif tool_type == 'wrench':
        # elongated box body + slightly wider ends
        body = f"""
      <collision name="body_col">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>0.200 0.025 0.010</size></box></geometry>
        {surf}
      </collision>
      <visual name="body_vis">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>0.200 0.025 0.010</size></box></geometry>
        <material><ambient>0.60 0.60 0.60 1</ambient><diffuse>0.60 0.60 0.60 1</diffuse></material>
      </visual>
      <collision name="end1_col">
        <pose>0.100 0 0 0 0 0</pose>
        <geometry><box><size>0.020 0.040 0.010</size></box></geometry>
        {surf}
      </collision>
      <visual name="end1_vis">
        <pose>0.100 0 0 0 0 0</pose>
        <geometry><box><size>0.020 0.040 0.010</size></box></geometry>
        <material><ambient>0.60 0.60 0.60 1</ambient><diffuse>0.60 0.60 0.60 1</diffuse></material>
      </visual>
      <collision name="end2_col">
        <pose>-0.100 0 0 0 0 0</pose>
        <geometry><box><size>0.020 0.035 0.010</size></box></geometry>
        {surf}
      </collision>
      <visual name="end2_vis">
        <pose>-0.100 0 0 0 0 0</pose>
        <geometry><box><size>0.020 0.035 0.010</size></box></geometry>
        <material><ambient>0.60 0.60 0.60 1</ambient><diffuse>0.60 0.60 0.60 1</diffuse></material>
      </visual>"""

    else:  # pliers (니퍼)
        # two jaw boxes + handle box
        body = f"""
      <collision name="body_col">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>0.150 0.040 0.015</size></box></geometry>
        {surf}
      </collision>
      <visual name="body_vis">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>0.150 0.040 0.015</size></box></geometry>
        <material><ambient>0.20 0.20 0.20 1</ambient><diffuse>0.20 0.20 0.20 1</diffuse></material>
      </visual>
      <visual name="jaw_vis">
        <pose>0.065 0 0 0 0 0</pose>
        <geometry><box><size>0.020 0.025 0.015</size></box></geometry>
        <material><ambient>0.50 0.50 0.50 1</ambient><diffuse>0.50 0.50 0.50 1</diffuse></material>
      </visual>"""

    return f"""<?xml version="1.0"?>
<sdf version="1.7">
  <model name="{instance_name}">
    <static>false</static>
    <link name="link">
      <inertial>
        <pose>0 0 0.01 0 0 0</pose>
        <mass>0.150</mass>
        <inertia>
          <ixx>5.0e-4</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>5.0e-4</iyy><iyz>0</iyz>
          <izz>1.0e-4</izz>
        </inertia>
      </inertial>
      {body}
    </link>
  </model>
</sdf>"""


def _random_positions(count, half_w, half_h, cx, cy, min_sep):
    positions = []
    for _ in range(count):
        for _ in range(300):
            x = cx + random.uniform(-half_w, half_w)
            y = cy + random.uniform(-half_h, half_h)
            if all(math.hypot(x - px, y - py) >= min_sep for px, py in positions):
                positions.append((x, y))
                break
        else:
            positions.append((x, y))
    return positions


def spawn_nodes(context, *args, **kwargs):
    num_bolts  = int(LaunchConfiguration('num_bolts').perform(context))
    num_nuts   = int(LaunchConfiguration('num_nuts').perform(context))
    min_sep    = float(LaunchConfiguration('min_separation').perform(context))
    world_name = LaunchConfiguration('world').perform(context)
    # name_seed: bolt_{seed}, bolt_{seed+1}, ..., nut_{seed}, ... 에서 시작.
    # 가제보 켜둔 채 두 번째 spawn 시 기존 이름과 충돌 회피용.
    # seed > 0이면 messy_place도 재spawn 안 함 (이미 있다고 가정).
    name_seed  = int(LaunchConfiguration('name_seed').perform(context))

    model_dir  = os.path.join(get_package_share_directory('dsr_gazebo2'), 'model')
    temp_files = []
    nodes      = []

    total   = num_bolts + num_nuts
    all_pos = _random_positions(
        total, MESSY_PLACE_HALF_W, MESSY_PLACE_HALF_H,
        MESSY_PLACE_CENTER_X, MESSY_PLACE_CENTER_Y, min_sep
    )

    # ── Bolts ────────────────────────────────────────────────────────────────
    for i, (x, y) in enumerate(all_pos[:num_bolts]):
        color = random.choice(COLOR_NAMES)
        name  = f'bolt_{i + name_seed}'
        roll  = math.pi / 2.0
        yaw   = random.uniform(-math.pi, math.pi)

        sdf_content = _bolt_sdf(color, name)
        tf = tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False)
        tf.write(sdf_content); tf.flush()
        temp_files.append(tf)

        nodes.append(ExecuteProcess(
            cmd=[
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-world', world_name, '-name', name, '-file', tf.name,
                '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{SPAWN_Z_BOLT:.4f}',
                '-R', f'{roll:.4f}', '-Y', f'{yaw:.4f}',
            ],
            output='log',
        ))

    # ── Nuts ─────────────────────────────────────────────────────────────────
    for i, (x, y) in enumerate(all_pos[num_bolts:num_bolts + num_nuts]):
        color = random.choice(COLOR_NAMES)
        shape = random.choice(NUT_SHAPES)
        name  = f'nut_{i + name_seed}'
        yaw   = random.uniform(-math.pi, math.pi)

        sdf_content = _nut_sdf(color, shape, name)
        tf = tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False)
        tf.write(sdf_content); tf.flush()
        temp_files.append(tf)

        nodes.append(ExecuteProcess(
            cmd=[
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-world', world_name, '-name', name, '-file', tf.name,
                '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{SPAWN_Z_NUT:.4f}',
                '-Y', f'{yaw:.4f}',
            ],
            output='log',
        ))

    # ── messy_place visual marker ─────────────────────────────────────────────
    # name_seed > 0이면 추가 spawn으로 간주 — 이미 messy_place 있으니 skip.
    if name_seed == 0:
        messy_sdf = os.path.join(model_dir, 'messy_place', 'model.sdf')
        nodes.append(ExecuteProcess(
            cmd=[
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-world', world_name, '-name', 'messy_place', '-file', messy_sdf,
                '-x', f'{MESSY_PLACE_CENTER_X}', '-y', f'{MESSY_PLACE_CENTER_Y}', '-z', '0.001',
            ],
            output='log',
        ))

    return nodes


def generate_launch_description():
    args = [
        DeclareLaunchArgument('num_bolts',     default_value='3',     description='Number of bolts to spawn'),
        DeclareLaunchArgument('num_nuts',      default_value='3',     description='Number of nuts to spawn'),
        DeclareLaunchArgument('min_separation',default_value='0.06',  description='Minimum distance between objects (m)'),
        DeclareLaunchArgument('world',         default_value='doobe', description='Ignition Gazebo world name'),
        DeclareLaunchArgument('name_seed',     default_value='0',
            description='Index offset for object names (e.g. 3 → bolt_3, nut_3, ...). '
                        '가제보 켜둔 채 추가 spawn 시 기존 이름과 안 겹치게 사용. '
                        '0보다 크면 messy_place 재spawn 안 함.'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=spawn_nodes)])
