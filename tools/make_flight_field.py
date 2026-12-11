#!/usr/bin/env python3
"""Writes the flight field of the Gazebo Harmonic world: ros2/models/flight_field.

    python tools/make_flight_field.py

A chase camera over a plain grey plane shows no motion at all.  The field gives the pilot something
to fly against: a 2 km x 2 km ground with 50 m squares, lines every 100 m and range rings around
the start, plain ground around it out to 3 km, a gate straight ahead of the launch, a ring of
pylons and four coloured towers that tell the directions apart.

Files written (the texture needs the Pillow package; the two text files do not):
    ros2/models/flight_field/model.config
    ros2/models/flight_field/model.sdf
    ros2/models/flight_field/materials/textures/field.png

Only the ground plane has a collision shape; pylons and towers are pictures to fly around.
"""

from __future__ import annotations

import math
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
MODEL_DIR = REPO_ROOT / "ros2" / "models" / "flight_field"
TEXTURE_FILE = "materials/textures/field.png"

FIELD_SIDE = 2000.0      # side of the textured square [m]
GROUND_SIDE = 3.0 * FIELD_SIDE  # side of the whole ground: plain squares around the textured one [m]
TEXTURE_PIXELS = 2048
SQUARE_SIDE = 50.0       # checker squares [m]
LINE_SPACING = 100.0     # darker lines [m]
RING_RADII = (100.0, 200.0, 300.0, 400.0, 500.0, 750.0)  # range rings around the start [m]

# colours (red, green, blue), 0 .. 255
GRASS_LIGHT = (120, 152, 98)
GRASS_DARK = (106, 138, 88)
LINE_COLOUR = (86, 114, 74)
AXIS_COLOUR = (226, 226, 212)
RING_COLOUR = (236, 206, 124)
PAD_COLOUR = (240, 240, 240)

GATE_DISTANCE = 150.0    # gate straight ahead of the launch direction (+x) [m]
GATE_HALF_WIDTH = 12.0
PYLON_RING_RADIUS = 150.0
PYLON_HEIGHT = 25.0
PYLON_RADIUS = 0.8
TOWER_DISTANCE = 400.0
TOWER_HEIGHT = 40.0
TOWER_RADIUS = 1.5

ORANGE = (1.0, 0.45, 0.10)
RED = (0.85, 0.10, 0.10)
WHITE = (0.95, 0.95, 0.95)
YELLOW = (0.95, 0.80, 0.10)
BLUE = (0.10, 0.30, 0.90)


def pixel(metres: float) -> float:
    """Texture coordinate of a position on the field (0 m = centre of the picture)."""
    return (metres + 0.5 * FIELD_SIDE) * TEXTURE_PIXELS / FIELD_SIDE


def write_texture(path: Path) -> None:
    from PIL import Image, ImageDraw  # only needed for the picture

    image = Image.new("RGB", (TEXTURE_PIXELS, TEXTURE_PIXELS), GRASS_LIGHT)
    draw = ImageDraw.Draw(image)
    squares = int(round(FIELD_SIDE / SQUARE_SIDE))
    for row in range(squares):
        for column in range(squares):
            if (row + column) % 2 == 0:
                continue
            left = pixel(column * SQUARE_SIDE - 0.5 * FIELD_SIDE)
            top = pixel(row * SQUARE_SIDE - 0.5 * FIELD_SIDE)
            side = SQUARE_SIDE * TEXTURE_PIXELS / FIELD_SIDE
            draw.rectangle([left, top, left + side - 1, top + side - 1], fill=GRASS_DARK)

    # The picture is symmetric (mirrored or turned by 90 degrees it looks the same), so it does not
    # matter how the renderer lays it on the plane.
    lines = int(round(FIELD_SIDE / LINE_SPACING))
    for index in range(1, lines):
        position = pixel(index * LINE_SPACING - 0.5 * FIELD_SIDE)
        draw.line([position, 0, position, TEXTURE_PIXELS], fill=LINE_COLOUR, width=2)
        draw.line([0, position, TEXTURE_PIXELS, position], fill=LINE_COLOUR, width=2)
    for radius in RING_RADII:
        draw.ellipse([pixel(-radius), pixel(-radius), pixel(radius), pixel(radius)], outline=RING_COLOUR, width=3)
    centre = pixel(0.0)
    draw.line([centre, 0, centre, TEXTURE_PIXELS], fill=AXIS_COLOUR, width=4)
    draw.line([0, centre, TEXTURE_PIXELS, centre], fill=AXIS_COLOUR, width=4)
    draw.rectangle([pixel(-5.0), pixel(-5.0), pixel(5.0), pixel(5.0)], fill=PAD_COLOUR)

    path.parent.mkdir(parents=True, exist_ok=True)
    image.save(path, format="PNG", optimize=True)


def colour_text(colour: tuple[float, float, float]) -> str:
    return " ".join(f"{channel:.3f}".rstrip("0").rstrip(".") for channel in colour) + " 1"


def plain_material(colour: tuple[float, float, float], indent: str) -> list[str]:
    return [
        f"{indent}<material>",
        f"{indent}  <ambient>{colour_text(colour)}</ambient>",
        f"{indent}  <diffuse>{colour_text(colour)}</diffuse>",
        f"{indent}  <specular>0.1 0.1 0.1 1</specular>",
        f"{indent}</material>",
    ]


def plane_visual(name: str, x: float, y: float, size_x: float, size_y: float,
                 material: list[str]) -> list[str]:
    return [
        f'      <visual name="{name}">',
        f"        <pose>{x:g} {y:g} 0 0 0 0</pose>",
        "        <geometry>",
        "          <plane>",
        "            <normal>0 0 1</normal>",
        f"            <size>{size_x:g} {size_y:g}</size>",
        "          </plane>",
        "        </geometry>",
        *material,
        "      </visual>",
    ]


def column_visual(name: str, x: float, y: float, radius: float, height: float,
                  colour: tuple[float, float, float]) -> list[str]:
    return [
        f'      <visual name="{name}">',
        f"        <pose>{x:.2f} {y:.2f} {0.5 * height:g} 0 0 0</pose>",
        "        <geometry>",
        "          <cylinder>",
        f"            <radius>{radius:g}</radius>",
        f"            <length>{height:g}</length>",
        "          </cylinder>",
        "        </geometry>",
        *plain_material(colour, "        "),
        "      </visual>",
    ]


def model_sdf() -> str:
    mean_grass = tuple(0.5 * (light + dark) / 255.0 for light, dark in zip(GRASS_LIGHT, GRASS_DARK))
    textured = [
        "        <material>",
        "          <ambient>1 1 1 1</ambient>",
        "          <diffuse>1 1 1 1</diffuse>",
        "          <specular>0.05 0.05 0.05 1</specular>",
        "          <pbr>",
        "            <metal>",
        f"              <albedo_map>{TEXTURE_FILE}</albedo_map>",
        "              <roughness>1.0</roughness>",
        "              <metalness>0.0</metalness>",
        "            </metal>",
        "          </pbr>",
        "        </material>",
    ]
    lines = [
        '<?xml version="1.0"?>',
        "<!-- Flight field of the bird2 world for Gazebo Harmonic.  Written by tools/make_flight_field.py;",
        "     edit there.  Only the ground has a collision shape. -->",
        '<sdf version="1.9">',
        '  <model name="flight_field">',
        "    <static>true</static>",
        '    <link name="ground">',
        '      <collision name="ground">',
        "        <geometry>",
        "          <plane>",
        "            <normal>0 0 1</normal>",
        f"            <size>{GROUND_SIDE:g} {GROUND_SIDE:g}</size>",
        "          </plane>",
        "        </geometry>",
        "      </collision>",
    ]
    lines += plane_visual("field", 0.0, 0.0, FIELD_SIDE, FIELD_SIDE, textured)

    # Plain ground around the textured square: eight squares of the same size, so that every edge
    # is shared corner to corner and nothing overlaps (no flicker, no gaps along the joints).
    surround = plain_material(mean_grass, "        ")
    for row, row_name in ((1, "north"), (0, "middle"), (-1, "south")):
        for column, column_name in ((-1, "west"), (0, "middle"), (1, "east")):
            if row == 0 and column == 0:
                continue  # the textured field itself
            lines += plane_visual(f"ground_{row_name}_{column_name}", column * FIELD_SIDE, row * FIELD_SIDE,
                                  FIELD_SIDE, FIELD_SIDE, surround)

    # Gate straight ahead of the launch, ring of pylons through it, towers on the four axes.
    lines += column_visual("gate_left", GATE_DISTANCE, GATE_HALF_WIDTH, PYLON_RADIUS, PYLON_HEIGHT, ORANGE)
    lines += column_visual("gate_right", GATE_DISTANCE, -GATE_HALF_WIDTH, PYLON_RADIUS, PYLON_HEIGHT, ORANGE)
    for index in range(1, 8):
        angle = math.radians(45.0 * index)
        colour = WHITE if index % 2 else RED
        lines += column_visual(f"pylon_{45 * index}", PYLON_RING_RADIUS * math.cos(angle),
                               PYLON_RING_RADIUS * math.sin(angle), PYLON_RADIUS, PYLON_HEIGHT, colour)
    for name, x, y, colour in (("tower_ahead", TOWER_DISTANCE, 0.0, RED), ("tower_behind", -TOWER_DISTANCE, 0.0, YELLOW),
                               ("tower_left", 0.0, TOWER_DISTANCE, BLUE), ("tower_right", 0.0, -TOWER_DISTANCE, WHITE)):
        lines += column_visual(name, x, y, TOWER_RADIUS, TOWER_HEIGHT, colour)

    lines += ["    </link>", "  </model>", "</sdf>", ""]
    return "\n".join(lines)


MODEL_CONFIG = """<?xml version='1.0'?>

<model>
  <name>flight_field</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>

  <author>
    <name>CK</name>
    <email>kdcs234@gmail.com</email>
  </author>

  <description>
    flight field for the bird2 ornithopter: marked ground, a gate, pylons and four coloured towers
    (written by tools/make_flight_field.py)
  </description>
</model>
"""


def main() -> int:
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    (MODEL_DIR / "model.config").write_text(MODEL_CONFIG, encoding="utf-8", newline="\n")
    (MODEL_DIR / "model.sdf").write_text(model_sdf(), encoding="utf-8", newline="\n")
    write_texture(MODEL_DIR / TEXTURE_FILE)
    for path in sorted(MODEL_DIR.rglob("*")):
        if path.is_file():
            print(f"{path.relative_to(REPO_ROOT).as_posix()}  {path.stat().st_size} bytes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
