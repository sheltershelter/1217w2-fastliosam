#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source "$HOME/.cache/scout-continuous-w2/install/local_setup.bash"
export ROS_DOMAIN_ID=172 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
sha256sum -c versions.txt
python3 replay.py 141441 141201 1059 1118 140122
python3 p0.py 1608 141441 141201 1059 1118 140122
python3 p1.py 1608 141441
python3 static.py
python3 check.py
python3 lead.py
python3 plot.py
