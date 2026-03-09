#!/usr/bin/env python3
"""Validate a fusion2urdf export: parse URDF structure, check meshes, verify joints."""

import re
import os
import sys
import xml.etree.ElementTree as ET


def xacro_to_urdf(description_dir):
    """Convert a fusion2urdf xacro export to plain URDF, return path to temp file."""
    urdf_dir = os.path.join(description_dir, 'urdf')
    meshes_dir = os.path.join(description_dir, 'meshes')
    pkg_name = os.path.basename(os.path.normpath(description_dir))

    xacro_file = [f for f in os.listdir(urdf_dir)
                  if f.endswith('.xacro') and 'material' not in f and 'trans' not in f and 'gazebo' not in f][0]
    xacro_path = os.path.join(urdf_dir, xacro_file)

    with open(xacro_path) as f:
        content = f.read()

    content = re.sub(r'xmlns:xacro="[^"]*"', '', content)
    content = re.sub(r'<xacro:include[^>]*/>\s*', '', content)
    content = content.replace(f'package://{pkg_name}/meshes/', meshes_dir + '/')

    tmp_path = '/tmp/fusion2urdf_test.urdf'
    with open(tmp_path, 'w') as f:
        f.write(content)
    return tmp_path


def validate(description_dir):
    meshes_dir = os.path.join(description_dir, 'meshes')
    tmp_path = xacro_to_urdf(description_dir)

    tree = ET.parse(tmp_path)
    root = tree.getroot()

    print(f"Robot: {root.attrib.get('name')}")
    links = root.findall('link')
    joints = root.findall('joint')
    print(f"Links: {len(links)}, Joints: {len(joints)}")
    print()

    try:
        import trimesh
        has_trimesh = True
    except ImportError:
        has_trimesh = False

    for link in links:
        name = link.attrib['name']
        mass_el = link.find('.//mass')
        mass = float(mass_el.attrib['value']) if mass_el is not None else None
        mesh_el = link.find('.//visual//mesh')

        print(f"Link '{name}':")
        print(f"  mass: {mass} kg")

        if mass is not None and mass == 0.0:
            print("  WARNING: mass is 0.0 - check physical materials in Fusion 360")

        if mesh_el is not None:
            stl_path = mesh_el.attrib['filename']
            scale = [float(x) for x in mesh_el.attrib.get('scale', '1 1 1').split()]
            exists = os.path.exists(stl_path)

            if has_trimesh and exists:
                mesh = trimesh.load(stl_path)
                size_m = (mesh.bounds[1] - mesh.bounds[0]) * scale[0]
                print(f"  mesh: OK ({len(mesh.vertices)} verts, {len(mesh.faces)} faces)")
                print(f"  bounding box (m): x={size_m[0]:.4f}, y={size_m[1]:.4f}, z={size_m[2]:.4f}")
                print(f"  watertight: {mesh.is_watertight}")
            elif not exists:
                print(f"  mesh: MISSING - {stl_path}")
            else:
                print(f"  mesh: exists (install trimesh for detailed check)")
        else:
            print(f"  no visual mesh")

    print()

    link_set = set(l.attrib['name'] for l in links)
    child_set = set()

    for joint in joints:
        jname = joint.attrib['name']
        jtype = joint.attrib['type']
        parent = joint.find('parent').attrib['link']
        child = joint.find('child').attrib['link']
        origin = joint.find('origin').attrib.get('xyz', '0 0 0')
        child_set.add(child)

        print(f"Joint '{jname}' ({jtype}): {parent} -> {child}")
        print(f"  origin: {origin}")

        axis_el = joint.find('axis')
        if axis_el is not None:
            axis = [float(x) for x in axis_el.attrib['xyz'].split()]
            mag = sum(a**2 for a in axis) ** 0.5
            status = "OK" if abs(mag - 1.0) < 0.01 else f"NOT NORMALIZED (mag={mag:.4f})"
            print(f"  axis: {axis} ({status})")

        limit_el = joint.find('limit')
        if limit_el is not None:
            lower = float(limit_el.attrib.get('lower', 0))
            upper = float(limit_el.attrib.get('upper', 0))
            print(f"  limits: [{lower}, {upper}] rad ({lower*57.2958:.1f} to {upper*57.2958:.1f} deg)")

    print()
    not_child = link_set - child_set - {'base_link'}
    if not_child:
        print(f"WARNING: Links not connected as child of any joint: {not_child}")

    missing_parents = set()
    for joint in joints:
        p = joint.find('parent').attrib['link']
        if p not in link_set:
            missing_parents.add(p)
    if missing_parents:
        print(f"WARNING: Joint parents referencing non-existent links: {missing_parents}")

    if not not_child and not missing_parents:
        print("All links connected. URDF structure is valid.")

    referenced = set(re.findall(r'meshes/([^"]+\.stl)', open(tmp_path).read()))
    all_stls = set(f for f in os.listdir(meshes_dir) if f.endswith('.stl'))
    missing = referenced - all_stls
    unreferenced = all_stls - referenced

    if missing:
        print(f"MISSING mesh files: {sorted(missing)}")
    if unreferenced:
        print(f"Unreferenced STL files ({len(unreferenced)})")

    print(f"\nPlain URDF saved to: {tmp_path}")
    return tmp_path


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <path_to_description_dir>")
        print(f"Example: {sys.argv[0]} ~/Downloads/fusion2urdf_description")
        sys.exit(1)
    validate(sys.argv[1])
