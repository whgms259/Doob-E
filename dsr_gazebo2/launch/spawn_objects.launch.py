# v1.6 | 2026.05.04 | messy_place 중심 x 수정: 0.472 → 0.4275
#
#  DooB-E — spawn_objects.launch.py
#  Spawns bolt and nut toy objects randomly within messy_place region.
#
#  messy_place center: (0.472, 0.050) m, size: 0.350 × 0.300 m
#  x range: [0.297, 0.647], y range: [-0.100, 0.200]
#
#  Launch arguments:
#    num_bolts      (default 3)    — number of bolt instances
#    num_nuts       (default 3)    — number of nut instances
#    min_separation (default 0.06) — minimum distance between object centers (m)
#    world          (default doobe) — Ignition Gazebo world name
#
#  Usage:
#    ros2 launch dsr_gazebo2 spawn_objects.launch.py num_bolts:=4 num_nuts:=4
#

import os
import random
import math
import tempfile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


MESSY_PLACE_CENTER_X = 0.4275
MESSY_PLACE_CENTER_Y = 0.050
MESSY_PLACE_HALF_W   = 0.140   # keep 35mm margin from 175mm half-width
MESSY_PLACE_HALF_H   = 0.110   # keep 40mm margin from 150mm half-height

SPAWN_Z_BOLT = 0.12   # drop from height so it settles flat
SPAWN_Z_NUT  = 0.04

COLORS = {
    'red':    (0.90, 0.10, 0.10),
    'yellow': (0.95, 0.80, 0.05),
    'green':  (0.10, 0.75, 0.15),
    'blue':   (0.10, 0.30, 0.90),
}
COLOR_NAMES = list(COLORS.keys())

# Friction high enough to prevent rolling/sliding on the floor
FRICTION_MU = 8.0


def _bolt_sdf(color_name: str, instance_name: str) -> str:
    r, g, b = COLORS[color_name]
    # shaft ambient is slightly darker than head for contrast
    rs, gs, bs = r * 0.75, g * 0.75, b * 0.75
    return f"""<?xml version="1.0"?>
<sdf version="1.7">
  <model name="{instance_name}">
    <static>false</static>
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

      <!-- Shaft: r=10mm h=43mm, bottom at z=0 in model frame -->
      <collision name="shaft_col">
        <pose>0 0 0.0215 0 0 0</pose>
        <geometry><cylinder><radius>0.010</radius><length>0.043</length></cylinder></geometry>
        <surface>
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
              <kp>5e5</kp>
              <kd>100</kd>
              <max_vel>0.02</max_vel>
              <min_depth>0.001</min_depth>
            </ode>
          </contact>
        </surface>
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

      <!-- Head: r=20mm h=14mm, on top of shaft -->
      <collision name="head_col">
        <pose>0 0 0.050 0 0 0</pose>
        <geometry><cylinder><radius>0.020</radius><length>0.014</length></cylinder></geometry>
        <surface>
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
              <kp>5e5</kp>
              <kd>100</kd>
              <max_vel>0.02</max_vel>
              <min_depth>0.001</min_depth>
            </ode>
          </contact>
        </surface>
      </collision>
      <visual name="head_vis">
        <pose>0 0 0.050 0 0 0</pose>
        <geometry><cylinder><radius>0.020</radius><length>0.014</length></cylinder></geometry>
        <material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
          <specular>0.5 0.5 0.5 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def _nut_sdf(color_name: str, instance_name: str) -> str:
    r, g, b = COLORS[color_name]
    return f"""<?xml version="1.0"?>
<sdf version="1.7">
  <model name="{instance_name}">
    <static>false</static>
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
      <!-- Flat cylinder: r=21.5mm h=13mm, bottom at z=0 -->
      <collision name="collision">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><cylinder><radius>0.0215</radius><length>0.013</length></cylinder></geometry>
        <surface>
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
              <kp>5e5</kp>
              <kd>100</kd>
              <max_vel>0.02</max_vel>
              <min_depth>0.001</min_depth>
            </ode>
          </contact>
        </surface>
      </collision>
      <visual name="visual">
        <pose>0 0 0.0065 0 0 0</pose>
        <geometry><cylinder><radius>0.0215</radius><length>0.013</length></cylinder></geometry>
        <material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
          <specular>0.5 0.5 0.5 1</specular>
        </material>
      </visual>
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

    model_dir = os.path.join(get_package_share_directory('dsr_gazebo2'), 'model')
    temp_files = []  # keep references so files aren't deleted during launch
    nodes = []

    total    = num_bolts + num_nuts
    all_pos  = _random_positions(
        total, MESSY_PLACE_HALF_W, MESSY_PLACE_HALF_H,
        MESSY_PLACE_CENTER_X, MESSY_PLACE_CENTER_Y, min_sep
    )

    # ── Bolts ────────────────────────────────────────────────────────────────
    for i, (x, y) in enumerate(all_pos[:num_bolts]):
        color = random.choice(COLOR_NAMES)
        name  = f'bolt_{i}'
        # Lay bolt on its side: roll=90° plus small random yaw for variety
        roll  = math.pi / 2.0
        yaw   = random.uniform(-math.pi, math.pi)

        sdf_content = _bolt_sdf(color, name)
        tf = tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False)
        tf.write(sdf_content)
        tf.flush()
        temp_files.append(tf)

        nodes.append(ExecuteProcess(
            cmd=[
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-world', world_name,
                '-name', name,
                '-file', tf.name,
                '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{SPAWN_Z_BOLT:.4f}',
                '-R', f'{roll:.4f}', '-Y', f'{yaw:.4f}',
            ],
            output='log',
        ))

    # ── Nuts ─────────────────────────────────────────────────────────────────
    for i, (x, y) in enumerate(all_pos[num_bolts:num_bolts + num_nuts]):
        color = random.choice(COLOR_NAMES)
        name  = f'nut_{i}'
        yaw   = random.uniform(-math.pi, math.pi)

        sdf_content = _nut_sdf(color, name)
        tf = tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False)
        tf.write(sdf_content)
        tf.flush()
        temp_files.append(tf)

        nodes.append(ExecuteProcess(
            cmd=[
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-world', world_name,
                '-name', name,
                '-file', tf.name,
                '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{SPAWN_Z_NUT:.4f}',
                '-Y', f'{yaw:.4f}',
            ],
            output='log',
        ))

    # ── messy_place visual marker ─────────────────────────────────────────────
    messy_sdf = os.path.join(model_dir, 'messy_place', 'model.sdf')
    nodes.append(ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', world_name,
            '-name', 'messy_place',
            '-file', messy_sdf,
            '-x', f'{MESSY_PLACE_CENTER_X}',
            '-y', f'{MESSY_PLACE_CENTER_Y}',
            '-z', '0.001',
        ],
        output='log',
    ))

    return nodes


def generate_launch_description():
    args = [
        DeclareLaunchArgument('num_bolts',      default_value='3',     description='Number of bolts to spawn'),
        DeclareLaunchArgument('num_nuts',        default_value='3',     description='Number of nuts to spawn'),
        DeclareLaunchArgument('min_separation',  default_value='0.06',  description='Minimum distance between objects (m)'),
        DeclareLaunchArgument('world',           default_value='doobe', description='Ignition Gazebo world name'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=spawn_nodes)])
