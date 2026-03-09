VENV := .venv
PYTHON := $(VENV)/bin/python
PIP := $(VENV)/bin/pip

.PHONY: setup clean validate view test-movement manual-joints

setup: $(VENV)/bin/activate

$(VENV)/bin/activate:
	python3 -m venv $(VENV)
	$(PIP) install --upgrade pip
	$(PIP) install -r requirements.txt

clean:
	rm -rf $(VENV) __pycache__

check-urdf-dir:
ifndef URDF_DIR
	$(error URDF_DIR is required. Example: make validate URDF_DIR=~/Downloads/my_robot_description)
endif

validate: setup check-urdf-dir
	$(PYTHON) validate_urdf.py $(URDF_DIR)

view: setup check-urdf-dir
	$(PYTHON) view_urdf.py $(URDF_DIR)

test-movement: setup check-urdf-dir
	$(PYTHON) test_movement.py $(URDF_DIR)

manual-joints: setup check-urdf-dir
	$(PYTHON) manual_joints.py $(URDF_DIR)
