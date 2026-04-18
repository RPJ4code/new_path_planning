import os

# Configuration
cell_size = 0.3
grid_size = 10
total_length = cell_size * grid_size # 3.0m
world_path = "../worlds/grid_environment.world"

world_xml = """<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <include>
      <uri>model://sun</uri>
    </include>
    <include>
      <uri>model://ground_plane</uri>
    </include>

    <model name="grid_and_walls">
      <static>true</static>
      <link name="base_link">
"""

# Generate Vertical Lines (Parallel to Y axis)
for i in range(grid_size + 1):
    x_pos = i * cell_size
    y_center = total_length / 2.0
    world_xml += f"""
        <visual name="v_line_{i}">
          <pose>{x_pos} {y_center} 0.001 0 0 0</pose>
          <geometry>
            <box><size>0.01 {total_length} 0.002</size></box>
          </geometry>
          <material><script><name>Gazebo/Black</name></script></material>
        </visual>"""

# Generate Horizontal Lines (Parallel to X axis)
for i in range(grid_size + 1):
    y_pos = i * cell_size
    x_center = total_length / 2.0
    world_xml += f"""
        <visual name="h_line_{i}">
          <pose>{x_center} {y_pos} 0.001 0 0 0</pose>
          <geometry>
            <box><size>{total_length} 0.01 0.002</size></box>
          </geometry>
          <material><script><name>Gazebo/Black</name></script></material>
        </visual>"""

# Add Bounding Walls (Height 0.25m)
wall_thickness = 0.1
wall_height = 0.25
z_center = wall_height / 2.0

walls = [
    ("wall_bottom", total_length / 2.0, -wall_thickness / 2.0, total_length + wall_thickness * 2, wall_thickness),
    ("wall_top", total_length / 2.0, total_length + wall_thickness / 2.0, total_length + wall_thickness * 2, wall_thickness),
    ("wall_left", -wall_thickness / 2.0, total_length / 2.0, wall_thickness, total_length),
    ("wall_right", total_length + wall_thickness / 2.0, total_length / 2.0, wall_thickness, total_length)
]

for name, x, y, w, d in walls:
    world_xml += f"""
        <collision name="{name}_col">
          <pose>{x} {y} {z_center} 0 0 0</pose>
          <geometry><box><size>{w} {d} {wall_height}</size></box></geometry>
        </collision>
        <visual name="{name}_vis">
          <pose>{x} {y} {z_center} 0 0 0</pose>
          <geometry><box><size>{w} {d} {wall_height}</size></box></geometry>
          <material><script><name>Gazebo/DarkGrey</name></script></material>
        </visual>"""

world_xml += """
      </link>
    </model>
"""

# Add Red Static Obstacles
obstacles = [(3, 3), (3, 7), (6, 9)]
obs_size = 0.2

for i, (cx, cy) in enumerate(obstacles):
    # Calculate the exact center coordinate of the cell
    x_pos = (cx * cell_size) + (cell_size / 2.0)
    y_pos = (cy * cell_size) + (cell_size / 2.0)
    z_pos = obs_size / 2.0
    
    world_xml += f"""
    <model name="obstacle_{i}">
      <static>true</static>
      <pose>{x_pos} {y_pos} {z_pos} 0 0 0</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>{obs_size} {obs_size} {obs_size}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{obs_size} {obs_size} {obs_size}</size></box></geometry>
          <material><script><name>Gazebo/Red</name></script></material>
        </visual>
      </link>
    </model>
    """

world_xml += """
  </world>
</sdf>
"""

# Save the file
os.makedirs(os.path.dirname(world_path), exist_ok=True)
with open(world_path, "w") as f:
    f.write(world_xml)

print(f"Successfully generated {world_path}")