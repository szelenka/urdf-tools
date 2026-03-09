# urdf-tools

CLI tools for validating, viewing, and interacting with URDF files exported from [fusion2urdf](https://github.com/syuntoku14/fusion2urdf).

## Setup

```bash
make setup
```

This creates a Python virtual environment and installs dependencies (numpy, trimesh, yourdfpy, lxml, scipy).

## Tools

All tools take a `URDF_DIR` argument pointing to the `_description` package directory exported by fusion2urdf.

### validate_urdf.py

Parse URDF structure, check mesh files exist, verify joint connectivity.

```bash
make validate URDF_DIR=~/Downloads/my_robot_description
```

### view_urdf.py

Export the robot as a static 3D GLB scene and open it (macOS Quick Look).

```bash
make view URDF_DIR=~/Downloads/my_robot_description
```

### test_movement.py

Automatically animate all joints through their range of motion in a 3D viewer. Supports mimic joints.

```bash
make test-movement URDF_DIR=~/Downloads/my_robot_description

# With mimic joints:
.venv/bin/python test_movement.py ~/Downloads/my_robot_description \
  --mimic "Revolute 5=Revolute 4:1.0:0.0"
```

### manual_joints.py

Browser-based interactive joint control with sliders and a Three.js 3D viewer.

```bash
make manual-joints URDF_DIR=~/Downloads/my_robot_description
```

## Requirements

- Python 3.10+
- macOS (view_urdf.py uses `open` for Quick Look; other tools are cross-platform)
