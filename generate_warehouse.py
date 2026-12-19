"""Generate the Gazebo world from the same grid used by the planner."""
import argparse

from pathlib import Path
from xml.etree import ElementTree as ET

from planner.common import Grid, PROJECT_DIR, load_config

OUTPUT = PROJECT_DIR / "worlds" / "mapf_warehouse.sdf"


def add_box(world, name, center, size, colors, *, collidable=True):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, (*center, 0, 0, 0)))
    link = ET.SubElement(model, "link", name="link")
    visual = ET.SubElement(link, "visual", name="visual")
    parts = [visual]
    if collidable:
        parts.append(ET.SubElement(link, "collision", name="collision"))

    for part in parts:
        geometry = ET.SubElement(part, "geometry")
        box = ET.SubElement(geometry, "box")
        ET.SubElement(box, "size").text = " ".join(map(str, size))

    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = colors[0]
    ET.SubElement(material, "diffuse").text = colors[1]


def main():
    from ament_index_python.packages import get_package_share_directory

    config = load_config()
    grid = Grid(**config["grid"])
    cell = grid.cell_size
    height = config["warehouse"]["shelf_height"]

    base = Path(get_package_share_directory("clearpath_gz")) / "worlds" / "empty.sdf"
    sdf = ET.parse(base)
    world = sdf.getroot().find("world")
    physics = world.find("physics")
    gravity = physics.find("gravity")
    if gravity is not None:
        physics.remove(gravity)
        if world.find("gravity") is None:
            world.insert(0, gravity)

    # Keep one contact surface at z=0. Lower the underlying plane's visual
    # slightly so it does not flicker through the warehouse floor.
    ground_visual = world.find("model[@name='ground_plane']/link/visual")
    ET.SubElement(ground_visual, "pose").text = "0 0 -0.002 0 0 0"
    x, y = grid.to_world((grid.rows + 1) / 2, (grid.cols + 1) / 2)
    add_box(
        world,
        "warehouse_floor",
        (x, y, -0.05),
        (grid.cols * cell, grid.rows * cell, 0.1),
        ("0.65 0.65 0.65 1", "0.75 0.75 0.75 1"),
        collidable=False,
    )

    for shelf in config["shelves"]:
        r1, r2, c1, c2 = shelf["cells"]
        if not (1 <= r1 <= r2 <= grid.rows and 1 <= c1 <= c2 <= grid.cols):
            raise ValueError(f"Invalid shelf coordinates: {shelf}")

        x, y = grid.to_world((r1 + r2) / 2, (c1 + c2) / 2)
        add_box(
            world,
            shelf["name"],
            (x, y, height / 2),
            ((c2 - c1 + 1) * cell, (r2 - r1 + 1) * cell, height),
            ("0.45 0.45 0.48 1", "0.65 0.65 0.68 1"),
        )

    ET.indent(sdf)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    sdf.write(OUTPUT, encoding="utf-8", xml_declaration=True)
    print(f"Generated {OUTPUT} with {len(config['shelves'])} shelves.")


if __name__ == "__main__":
    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
