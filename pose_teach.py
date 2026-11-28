#!/usr/bin/env python3
"""
pose_teach.py - record arm poses (move the arms by hand) and hand poses (set the fingers here).
The arms are only READ, never commanded. The fingers are moved only when you type L ... or R ...

Robot on the gantry in zero torque (L2+Y), so the arms are limp and can be moved by hand:
    PYTHONPATH=~/pyserial-3.5-py2.py3-none-any.whl ~/miniconda3/envs/tv/bin/python pose_teach.py

Commands (+ Enter):
    (just Enter)          show waist + arm angles and both hands' finger angles
    arm tray_wide         save the CURRENT ARM pose under that name
    diff tray_wide tray_clap           which joints differ between two saved arm poses
    L 1000 1000 1000 1000 1000 1000    set left fingers  (pinky ring middle index thumb_bend thumb_rot)
    R 500 -1 -1 -1 -1 -1               set right fingers (-1 = leave that finger as it is)
    L open / R open                    all fingers open
    F 200                 finger force limit in grams for the next L/R command (max 400)
    force                 show both hands' measured finger forces (grams)
    hand pinch            save BOTH hands' current finger angles + the force limit under that name
    list                  show saved names
    q                     quit
Everything goes to poses.json, which prize.py reads later.
"""
import json
import os
import struct
import sys
import time

import serial
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

import hand_test as hand

FILE = "poses.json"
JOINTS = list(range(12, 29))          # waist 12-14, left arm 15-21, right arm 22-28
NAMES = ["sh_pitch", "sh_roll", "sh_yaw", "elbow", "wr_roll", "wr_pitch", "wr_yaw"]
MAX_FORCE_G = 400                     # the DFQ's rated finger force
TEACH_SPEED = 300                     # slow
FORCE_ACT = 1582                      # register: measured finger forces (6 x int16, grams)
DIFF_SHOWN = 0.05                     # rad; smaller differences count as "unchanged"

latest = {"t": 0.0, "q": None}
force_limit = {"g": 150}              # fingers stop closing at this force (change with F)


def read_forces(ser):
    ser.reset_input_buffer()
    ser.write(hand.read_frame(FORCE_ACT, 12))
    reply = ser.read(20)
    hand.check_reply(reply, 20, "read forces")
    return list(struct.unpack("<6h", reply[7:19]))


def diff(poses, a, b):
    if a not in poses["arm"] or b not in poses["arm"]:
        print("  unknown arm pose name (see list)")
        return
    pa, pb = poses["arm"][a], poses["arm"][b]
    changed = [(j, pb[j] - pa[j]) for j in pa if abs(pb[j] - pa[j]) > DIFF_SHOWN]
    for j, d in changed:
        group = "waist" if int(j) < 15 else ("left " if int(j) < 22 else "right")
        name = ["yaw", "roll", "pitch"][int(j) - 12] if int(j) < 15 else NAMES[(int(j) - 15) % 7]
        print(f"  {group} {name}({j}): {pa[j]:+.2f} -> {pb[j]:+.2f}  ({d:+.2f})")
    print(f"  {len(changed)} joints changed more than {DIFF_SHOWN} rad")


def on_state(msg):
    latest["t"] = time.monotonic()
    latest["q"] = [msg.motor_state[i].q for i in range(29)]


def show(q, hands):
    print(f"  waist  yaw {q[12]:+.2f}  roll {q[13]:+.2f}  pitch {q[14]:+.2f}")
    for side, first in (("left ", 15), ("right", 22)):
        print(f"  {side}  " + "  ".join(f"{n}({first + k}) {q[first + k]:+.2f}" for k, n in enumerate(NAMES)))
    for side, ser in hands.items():
        print(f"  {side} hand  {hand.read_angles(ser)}")


def set_fingers(ser, words):
    values = [1000] * 6 if words == ["open"] else [int(w) for w in words]
    if len(values) != 6 or any(not (v == -1 or 0 <= v <= 1000) for v in values):
        print("  need 6 values, each 0..1000 or -1")
        return
    hand.write_six(ser, hand.FORCE_SET, [force_limit["g"]] * 6, "force")
    hand.write_six(ser, hand.SPEED_SET, [TEACH_SPEED] * 6, "speed")
    hand.write_six(ser, hand.ANGLE_SET, values, "angle")


def main():
    ChannelFactoryInitialize(0, "eth0")
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_state, 10)
    hands = {s: serial.Serial(hand.PORTS[s], 115200, timeout=0.1) for s in ("left", "right")}
    time.sleep(1.0)
    if latest["q"] is None:
        print("No rt/lowstate. Robot on? Right network?")
        return 1

    poses = json.load(open(FILE)) if os.path.exists(FILE) else {}
    poses.setdefault("arm", {})
    poses.setdefault("hand", {})
    print("Ready. Enter = show | arm NAME | diff A B | L/R 6 values or open | F grams | force | hand NAME | list | q")
    while True:
        words = input("> ").split()
        if time.monotonic() - latest["t"] > 0.5:
            print("  state is old - is the robot still on?")
            continue
        q = latest["q"]
        try:
            if not words:
                show(q, hands)
            elif words[0] == "q":
                return 0
            elif words[0] == "list":
                print("  arm: ", ", ".join(poses["arm"]) or "(none)")
                print("  hand:", ", ".join(poses["hand"]) or "(none)")
            elif words[0] == "diff" and len(words) == 3:
                diff(poses, words[1], words[2])
            elif words[0] == "F" and len(words) == 2:
                force_limit["g"] = max(0, min(MAX_FORCE_G, int(words[1])))
                print(f"  force limit {force_limit['g']} g (used by the next L/R command)")
            elif words[0] == "force":
                for s, ser in hands.items():
                    print(f"  {s} forces (g)  {read_forces(ser)}")
            elif words[0] in ("L", "R") and len(words) > 1:
                set_fingers(hands["left" if words[0] == "L" else "right"], words[1:])
            elif words[0] in ("arm", "hand") and len(words) == 2:
                kind, name = words
                if name in poses[kind] and input(f"  {kind} '{name}' exists. overwrite? (y/n) ").strip() != "y":
                    continue
                if kind == "arm":
                    poses["arm"][name] = {str(j): round(q[j], 3) for j in JOINTS}
                else:
                    poses["hand"][name] = {s: hand.read_angles(ser) for s, ser in hands.items()}
                    poses["hand"][name]["force_g"] = force_limit["g"]
                with open(FILE, "w") as f:
                    json.dump(poses, f, indent=1)
                show(q, hands)
                print(f"  saved {kind} '{name}'")
            else:
                print("  ? Enter = show | arm NAME | diff A B | L/R 6 values or open | F grams | force | hand NAME | list | q")
        except Exception as e:                        # a bad serial reply must not end the session
            print("  error:", e)


if __name__ == "__main__":
    sys.exit(main())
