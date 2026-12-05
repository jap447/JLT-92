#!/bin/bash
set -e

# Compatible dependencies for the ROS Noetic / Python 3.8 container.
# Avoid uninstalling Ubuntu's apt-owned packages when installing this pair.
python3 -m pip install --ignore-installed --no-deps "numpy==1.23.5" "scipy==1.10.1"

# Version used by the HW4 planning code called from HW5.
python3 -m pip install "networkx==2.8.8"
