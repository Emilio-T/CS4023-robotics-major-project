
from pathlib import Path
import yaml
from PIL import Image

# Everything is located in this script's folder
MAP_DIR = Path(__file__).parent

YAML_FILE = MAP_DIR / "repfB4_map.yaml"
OUTPUT_FILE = MAP_DIR.parent / "worlds" / "repfB4_world.sdf"

WALL_HEIGHT = 2.0

# Load map configuration
with open(YAML_FILE, "r") as file:
    map_data = yaml.safe_load(file)

resolution = map_data["resolution"]
origin_x, origin_y, origin_yaw = map_data["origin"]
occupied_thresh = map_data["occupied_thresh"]
negate = map_data.get("negate", 0)

image_path = MAP_DIR / map_data["image"]

# Load image
image = Image.open(image_path).convert("L")
width, height = image.size
pixels = image.load()

world_width = width * resolution
world_height = height * resolution

floor_x = origin_x + world_width / 2
floor_y = origin_y + world_height / 2

# Identify occupied pixels
occupied = []
threshold = 255 * (1 - occupied_thresh)

for y in range(height):
    row = []

    for x in range(width):
        value = pixels[x, y]

        if negate:
            is_occupied = value >= 255 * occupied_thresh
        else:
            is_occupied = value <= threshold

        row.append(is_occupied)

    occupied.append(row)

# Find horizontal occupied runs
row_runs = []

for row in occupied:
    runs = []
    x = 0

    while x < width:
        if row[x]:
            start = x

            while x < width and row[x]:
                x += 1

            runs.append((start, x))
        else:
            x += 1

    row_runs.append(runs)

# Merge matching runs vertically
active = {}
rectangles = []

for y, runs in enumerate(row_runs):
    current = set(runs)

    for run, start_y in list(active.items()):
        if run not in current:
            rectangles.append((run[0], start_y, run[1], y))
            del active[run]

    for run in runs:
        if run not in active:
            active[run] = y

for run, start_y in active.items():
    rectangles.append((run[0], start_y, run[1], height))

# Begin SDF file
sdf = [
    '<?xml version="1.0" ?>',
    '<sdf version="1.9">',
    '  <world name="repfB4">',
    '    <gravity>0 0 -9.8</gravity>',
    '    <physics name="default_physics" type="ignored">',
    '      <max_step_size>0.001</max_step_size>',
    '      <real_time_factor>1.0</real_time_factor>',
    '    </physics>',
    '    <light name="sun" type="directional">',
    '      <pose>0 0 10 0 0 0</pose>',
    '      <direction>-0.5 0.1 -0.9</direction>',
    '      <diffuse>0.8 0.8 0.8 1</diffuse>',
    '      <cast_shadows>true</cast_shadows>',
    '    </light>',
    '    <model name="floor">',
    '      <static>true</static>',
    '      <link name="floor_link">',
    f'        <pose>{floor_x} {floor_y} -0.05 0 0 0</pose>',
    '        <collision name="floor_collision">',
    '          <geometry>',
    f'            <box><size>{world_width} {world_height} 0.1</size></box>',
    '          </geometry>',
    '        </collision>',
    '        <visual name="floor_visual">',
    '          <geometry>',
    f'            <box><size>{world_width} {world_height} 0.1</size></box>',
    '          </geometry>',
    '          <material>',
    '            <ambient>0.78 0.78 0.78 1</ambient>',
    '            <diffuse>0.78 0.78 0.78 1</diffuse>',
    '          </material>',
    '        </visual>',
    '      </link>',
    '    </model>',
    '    <model name="map_geometry">',
    '      <static>true</static>',
    '      <link name="walls">',
]

# Create geometry for occupied regions
for i, (x0, y0, x1, y1) in enumerate(rectangles):
    box_width = (x1 - x0) * resolution
    box_depth = (y1 - y0) * resolution

    center_x = origin_x + ((x0 + x1) / 2) * resolution
    center_y = origin_y + (height - (y0 + y1) / 2) * resolution

    pose = f"{center_x} {center_y} {WALL_HEIGHT / 2} 0 0 0"
    size = f"{box_width} {box_depth} {WALL_HEIGHT}"

    for element in ("collision", "visual"):
        sdf.extend([
            f'        <{element} name="{element}_{i}">',
            f'          <pose>{pose}</pose>',
            '          <geometry>',
            f'            <box><size>{size}</size></box>',
            '          </geometry>',
        ])

        if element == "visual":
            sdf.extend([
                '          <material>',
                '            <ambient>0.35 0.36 0.38 1</ambient>',
                '            <diffuse>0.35 0.36 0.38 1</diffuse>',
                '          </material>',
            ])

        sdf.append(f'        </{element}>')

sdf.extend([
    '      </link>',
    '    </model>',
    '  </world>',
    '</sdf>',
])

# Write world file
OUTPUT_FILE.parent.mkdir(parents=True, exist_ok=True)

with open(OUTPUT_FILE, "w") as file:
    file.write("\n".join(sdf))

print("Gazebo world created!")
print(f"Map dimensions: {world_width:.2f}m x {world_height:.2f}m")
print(f"Occupied regions: {len(rectangles)}")
print(f"Saved to: {OUTPUT_FILE}")
