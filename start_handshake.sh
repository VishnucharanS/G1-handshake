#!/bin/bash
sleep 30
chmod 666 /dev/ttyUSB1 /dev/ttyUSB2
cd /home/unitree
while true; do
  echo "=== start $(date) ===" >> /home/unitree/handshake.log
  sudo -u unitree env \
    CYCLONEDDS_URI=/home/unitree/cyclonedds_ws/cyclonedds.xml \
    LD_LIBRARY_PATH=/home/unitree/cyclonedds_ws/install/cyclonedds/lib \
    PYTHONPATH=/home/unitree/pyserial-3.5-py2.py3-none-any.whl \
    /home/unitree/miniconda3/envs/tv/bin/python -u /home/unitree/handshake.py --wait-state 120 \
    >> /home/unitree/handshake.log 2>&1
  sleep 5
done
