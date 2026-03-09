#!/usr/bin/env python3
"""View a fusion2urdf export as a static 3D GLB scene. Opens in macOS Quick Look."""

import os
import sys
import numpy as np
import trimesh
import xml.etree.ElementTree as ET
from validate_urdf import xacro_to_urdf


def view(description_dir):
    tmp_path = xacro_to_urdf(description_dir)
    tree = ET.parse(tmp_path)
    root = tree.getroot()

    scene = trimesh.Scene()

    # Parse link visual data
    link_data = {}
    for link in root.findall('link'):
        name = link.attrib['name']
        mesh_el = link.find('.//visual//mesh')
        origin_el = link.find('.//visual/origin')
        if mesh_el is not None:
            stl_path = mesh_el.attrib['filename']
            scale = [float(x) for x in mesh_el.attrib.get('scale', '1 1 1').split()]
            xyz = [float(x) for x in origin_el.attrib.get('xyz', '0 0 0').split()] if origin_el is not None else [0, 0, 0]
            link_data[name] = {'stl': stl_path, 'scale': scale, 'visual_xyz': xyz}

    # Build world positions from joint tree (base_link at origin)
    link_world_xyz = {'base_link': [0, 0, 0]}
    for joint in root.findall('joint'):
        parent = joint.find('parent').attrib['link']
        child = joint.find('child').attrib['link']
        origin_el = joint.find('origin')
        joint_xyz = [float(x) for x in origin_el.attrib.get('xyz', '0 0 0').split()]
        parent_pos = link_world_xyz.get(parent, [0, 0, 0])
        link_world_xyz[child] = [p + j for p, j in zip(parent_pos, joint_xyz)]

    # Assign distinct colors per link
    color_palette = [
        [180, 180, 190, 255],
        [220, 60, 60, 255],
        [60, 160, 60, 255],
        [60, 100, 220, 255],
        [220, 180, 40, 255],
        [180, 60, 220, 255],
        [60, 200, 200, 255],
    ]

    for i, (name, data) in enumerate(link_data.items()):
        if not os.path.exists(data['stl']):
            print(f"Skipping {name}: mesh not found at {data['stl']}")
            continue
        mesh = trimesh.load(data['stl'])
        mesh.apply_scale(data['scale'][0])

        vx, vy, vz = data['visual_xyz']
        wx, wy, wz = link_world_xyz.get(name, [0, 0, 0])
        transform = np.eye(4)
        transform[0, 3] = wx + vx
        transform[1, 3] = wy + vy
        transform[2, 3] = wz + vz
        mesh.apply_transform(transform)

        color = color_palette[i % len(color_palette)]
        mesh.visual.face_colors = color
        scene.add_geometry(mesh, node_name=name)

    out_glb = '/tmp/fusion2urdf_scene.glb'
    scene.export(out_glb)
    print(f"3D scene exported to: {out_glb}")
    print(f"Scene bounds:\n  min: {scene.bounds[0]}\n  max: {scene.bounds[1]}")
    print(f"Scene extents: {scene.extents}")

    # Open on macOS
    if sys.platform == 'darwin':
        os.system(f'open "{out_glb}"')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <path_to_description_dir>")
        print(f"Example: {sys.argv[0]} ~/Downloads/fusion2urdf_description")
        sys.exit(1)
    view(sys.argv[1])
