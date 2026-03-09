#!/usr/bin/env python3
"""
Interactive joint movement tester for fusion2urdf exports.

Opens a 3D viewer that automatically cycles each joint through its
range of motion so you can verify movement is correct.

Supports mimic joints via command-line arguments.

Controls:
  - Mouse to rotate/pan/zoom the 3D view
  - Close window to exit

Usage:
  test_movement.py <description_dir> [--mimic CHILD=PARENT:MULTIPLIER:OFFSET ...]

Examples:
  # Basic animation, all joints in sync:
  test_movement.py ~/Downloads/fusion2urdf_description

  # Make "Revolute 5" mimic "Revolute 4" with multiplier=1.0, offset=0.0:
  test_movement.py ~/Downloads/fusion2urdf_description --mimic "Revolute 5=Revolute 4:1.0:0.0"

  # Mimic with opposite direction:
  test_movement.py ~/Downloads/fusion2urdf_description --mimic "Revolute 5=Revolute 4:-1.0:0.0"
"""

import os
import sys
import time
import argparse
import numpy as np
from validate_urdf import xacro_to_urdf


def parse_mimic_args(mimic_list):
    """Parse mimic arguments into a dict: {child_name: (parent_name, multiplier, offset)}"""
    mimics = {}
    if not mimic_list:
        return mimics
    for spec in mimic_list:
        child, rest = spec.split('=', 1)
        parts = rest.split(':')
        parent = parts[0]
        multiplier = float(parts[1]) if len(parts) > 1 else 1.0
        offset = float(parts[2]) if len(parts) > 2 else 0.0
        mimics[child.strip()] = (parent.strip(), multiplier, offset)
    return mimics


def test_movement(description_dir, mimics=None):
    tmp_path = xacro_to_urdf(description_dir)
    print(f"Loading URDF: {tmp_path}")

    try:
        import yourdfpy
    except ImportError:
        print("Error: yourdfpy not installed. Run:")
        print("  pip install yourdfpy")
        sys.exit(1)

    robot = yourdfpy.URDF.load(
        tmp_path,
        build_collision_scene_graph=False,
        load_collision_meshes=False,
    )

    print(f"Robot: {robot.robot.name}")
    print(f"Links: {len(robot.robot.links)}")
    print(f"Joints: {len(robot.robot.joints)}")
    print()

    actuated = robot.actuated_joint_names
    if not actuated:
        print("No actuated joints found (all joints are fixed).")
        print("Showing static model.")
        robot.show(collision_geometry=False)
        return

    joint_limits = []
    joint_name_to_idx = {}
    print("Actuated joints:")
    for i, name in enumerate(actuated):
        j = next(j for j in robot.robot.joints if j.name == name)
        lower = j.limit.lower if j.limit else -3.14159
        upper = j.limit.upper if j.limit else 3.14159
        is_mimic = name in (mimics or {})
        mimic_info = ""
        if is_mimic:
            parent_name, mult, off = mimics[name]
            mimic_info = f"  [mimics '{parent_name}' x{mult} +{off}]"
        print(f"  [{i+1}] {name} ({j.type}): [{lower:.3f}, {upper:.3f}] rad "
              f"({lower*57.2958:.1f} to {upper*57.2958:.1f} deg){mimic_info}")
        joint_limits.append((lower, upper))
        joint_name_to_idx[name] = i

    # Validate mimic references
    if mimics:
        for child, (parent, _, _) in mimics.items():
            if child not in joint_name_to_idx:
                print(f"\nWARNING: Mimic child '{child}' not found in joints. Available: {list(joint_name_to_idx.keys())}")
            if parent not in joint_name_to_idx:
                print(f"\nWARNING: Mimic parent '{parent}' not found in joints. Available: {list(joint_name_to_idx.keys())}")

    print()
    print("Animating joints through their range of motion.")
    if mimics:
        print(f"Mimic joints active: {len(mimics)}")
    print()

    n_joints = len(actuated)
    cfg = np.zeros(n_joints)
    state = {
        'start_time': time.time(),
        'speed': 0.5,
    }

    def animation_callback(scene):
        t = time.time() - state['start_time']
        phase = t * state['speed']
        alpha = (np.sin(phase * 2 * np.pi) + 1.0) / 2.0

        # First pass: set all non-mimic joints
        for i in range(n_joints):
            name = actuated[i]
            if mimics and name in mimics:
                continue  # handle in second pass
            lower, upper = joint_limits[i]
            cfg[i] = lower + alpha * (upper - lower)

        # Second pass: apply mimic relationships
        if mimics:
            for child_name, (parent_name, multiplier, offset) in mimics.items():
                if child_name in joint_name_to_idx and parent_name in joint_name_to_idx:
                    parent_idx = joint_name_to_idx[parent_name]
                    child_idx = joint_name_to_idx[child_name]
                    child_lower, child_upper = joint_limits[child_idx]
                    value = cfg[parent_idx] * multiplier + offset
                    cfg[child_idx] = np.clip(value, child_lower, child_upper)

        robot.update_cfg(cfg)

    robot.show(collision_geometry=False, callback=animation_callback)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Test URDF joint movement')
    parser.add_argument('description_dir', help='Path to the _description package directory')
    parser.add_argument('--mimic', nargs='*', default=[],
                        help='Mimic joint specs: "ChildJoint=ParentJoint:multiplier:offset"')
    args = parser.parse_args()

    mimics = parse_mimic_args(args.mimic)
    test_movement(args.description_dir, mimics)
