#!/usr/bin/env python3
"""
get_mode.py - READ-ONLY: asks Unitree's locomotion service which mode the robot is in.
Run ON the robot:  ~/miniconda3/envs/tv/bin/python get_mode.py
Run it once in each mode (damping, locked standing, running mode, standing still after
double-click START) and note what it prints. It only uses the GET requests; it changes nothing.
"""
import json
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.g1.loco import g1_loco_api as api

ChannelFactoryInitialize(0, "eth0")
client = LocoClient()
client.SetTimeout(3.0)
client.Init()

for name in ("ROBOT_API_ID_LOCO_GET_FSM_ID", "ROBOT_API_ID_LOCO_GET_FSM_MODE",
             "ROBOT_API_ID_LOCO_GET_BALANCE_MODE", "ROBOT_API_ID_LOCO_GET_STAND_HEIGHT"):
    api_id = getattr(api, name, None)
    if api_id is None:
        print(f"{name}: not in this SDK version")
        continue
    code, data = client._Call(api_id, json.dumps({}))
    print(f"{name:36s} code={code}  data={data}")
