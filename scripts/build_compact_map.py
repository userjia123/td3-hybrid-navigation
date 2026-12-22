#!/usr/bin/env python3
"""Rasterize the axis-aligned collision boxes of the compact Gazebo world."""
from pathlib import Path
from xml.etree import ElementTree as ET

SRC = Path(__file__).resolve().parents[1] / "src"
AWS = SRC / "aws_robomaker_small_warehouse_world"
OUTPUT = SRC / "nav_global_planner/maps/compact"
RESOLUTION = 0.05
SIZE = 200
HALF = RESOLUTION * SIZE / 2


def position(node):
    x, y, _, roll, pitch, yaw = map(float, node.findtext("pose").split())
    if roll or pitch or yaw:
        raise ValueError("The compact map requires axis-aligned boxes")
    return x, y


def boxes():
    world = ET.parse(AWS / "worlds/compact_training_warehouse.world")
    for wall in world.findall(".//model[@name='warehouse_boundary']/link/collision"):
        width, height, _ = map(float, wall.findtext("geometry/box/size").split())
        yield (*position(wall), width, height)
    rack = ET.parse(AWS / "models/compact_training_rack/model.sdf")
    collision = rack.find(".//collision")
    dx, dy = position(collision)
    width, height, _ = map(float, collision.findtext("geometry/box/size").split())
    for model in world.findall(".//include"):
        if model.findtext("uri") == "model://compact_training_rack":
            x, y = position(model)
            yield x + dx, y + dy, width, height


def render():
    obstacles = list(boxes())
    if len(obstacles) != 8:
        raise ValueError("Expected four walls and four racks")
    pixels = bytearray()
    for row in range(SIZE):
        y = HALF - (row + 0.5) * RESOLUTION
        for col in range(SIZE):
            x = (col + 0.5) * RESOLUTION - HALF
            hit = any(abs(x - cx) <= w / 2 + 1e-8 and abs(y - cy) <= h / 2 + 1e-8
                      for cx, cy, w, h in obstacles)
            pixels.append(0 if hit else (254 if max(abs(x), abs(y)) < 4.4 else 205))
    return f"P5\n{SIZE} {SIZE}\n255\n".encode() + pixels


if __name__ == "__main__":
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "compact.pgm").write_bytes(render())
    (OUTPUT / "compact.yaml").write_bytes((
        f"image: compact.pgm\nresolution: {RESOLUTION}\n"
        f"origin: [{-HALF}, {-HALF}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    ).encode())
