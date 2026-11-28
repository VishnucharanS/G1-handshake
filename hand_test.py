#!/usr/bin/env python3
"""
hand_test.py - first test of the Inspire RH56DFQ hands on the G1 (runs ON the robot).

Talks the hand's own serial protocol ("EB 90" frames, 115200 baud, id 1), the same bytes as
the grove-g1 driver uses. Registers (each value is a 2-byte little-endian int16, six fingers):
  ANGLE_SET 1486  target, 0 = closed ... 1000 = open, -1 = leave this finger alone
  FORCE_SET 1498  grip force limit per finger, grams
  SPEED_SET 1522  speed limit per finger, 0 ... 1000
  ANGLE_ACT 1546  measured position
Finger order: pinky, ring, middle, index, thumb bend, thumb rotation.

Usage (on the robot):
  PYTHONPATH=~/pyserial-3.5-py2.py3-none-any.whl python3 hand_test.py --read     # only read
  PYTHONPATH=~/pyserial-3.5-py2.py3-none-any.whl python3 hand_test.py            # middle finger open
  PYTHONPATH=~/pyserial-3.5-py2.py3-none-any.whl python3 hand_test.py --back     # ... then back
Options: --hand left|right|both (default both), --port to override the device.
"""
import argparse
import struct
import sys
import time

import serial

PORTS = {"left": "/dev/ttyUSB1", "right": "/dev/ttyUSB2"}
HAND_ID = 1
ANGLE_SET, FORCE_SET, SPEED_SET, ANGLE_ACT = 1486, 1498, 1522, 1546
FINGERS = ["pinky", "ring", "middle", "index", "thumb_bend", "thumb_rot"]
MIDDLE = 2
SAFE_FORCE_G = 300      # grams per finger (the DFQ is rated 400)
SAFE_SPEED = 300        # 0..1000, slow on purpose for a first test


def checksum(frame):
    return sum(frame[2:]) & 0xFF


def read_frame(address, length):
    f = [0xEB, 0x90, HAND_ID, 4, 0x11, address & 0xFF, address >> 8, length]
    return bytes(f + [checksum(f)])


def write_frame(address, data):
    f = [0xEB, 0x90, HAND_ID, 3 + len(data), 0x12, address & 0xFF, address >> 8] + list(data)
    return bytes(f + [checksum(f)])


def check_reply(reply, expected_len, what):
    if len(reply) != expected_len:
        raise IOError(f"{what}: got {len(reply)} bytes, expected {expected_len} "
                      f"(reply: {reply.hex(' ') or 'nothing'})")
    if reply[0] != 0x90 or reply[1] != 0xEB:
        raise IOError(f"{what}: bad start {reply[:2].hex(' ')}")
    if checksum(reply[:-1]) != reply[-1]:
        raise IOError(f"{what}: bad checksum in {reply.hex(' ')}")


def read_angles(ser):
    ser.reset_input_buffer()
    ser.write(read_frame(ANGLE_ACT, 12))
    reply = ser.read(7 + 12 + 1)
    check_reply(reply, 20, "read angles")
    return list(struct.unpack("<6h", reply[7:19]))


def write_six(ser, address, values, what):
    ser.reset_input_buffer()
    ser.write(write_frame(address, struct.pack("<6h", *values)))
    reply = ser.read(9)
    check_reply(reply, 9, what)


def show(name, angles):
    print(f"  {name:5s} " + "  ".join(f"{f}={a:4d}" for f, a in zip(FINGERS, angles)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--hand", choices=["left", "right", "both"], default="both")
    p.add_argument("--read", action="store_true", help="only read, never write")
    p.add_argument("--back", action="store_true", help="after opening, return the middle finger")
    p.add_argument("--port", help="override the serial device (one hand)")
    args = p.parse_args()

    hands = ["left", "right"] if args.hand == "both" else [args.hand]
    ser = {}
    for h in hands:
        port = args.port or PORTS[h]
        try:
            ser[h] = serial.Serial(port, 115200, timeout=0.1)
        except Exception as e:
            print(f"{h}: cannot open {port}: {e}")
            return 1

    start = {}
    for h in hands:
        try:
            start[h] = read_angles(ser[h])
        except IOError as e:
            print(f"{h}: no valid answer from the hand. {e}")
            print("   Check: robot on, plug at the wrist and at the back, right port, nothing else using it.")
            return 1
    print("Start positions (0 = closed, 1000 = open):")
    for h in hands:
        show(h, start[h])
    if args.read:
        return 0

    input("\nKeep fingers and objects away from the hands. Press Enter to open the MIDDLE finger...")
    for h in hands:
        write_six(ser[h], FORCE_SET, [SAFE_FORCE_G] * 6, f"{h} force limit")
        write_six(ser[h], SPEED_SET, [SAFE_SPEED] * 6, f"{h} speed limit")
        target = [-1] * 6                     # -1 = leave every other finger exactly where it is
        target[MIDDLE] = 1000
        write_six(ser[h], ANGLE_SET, target, f"{h} angle")

    t0 = time.time()
    try:
        while time.time() - t0 < 4.0:
            line = []
            for h in hands:
                a = read_angles(ser[h])
                line.append(f"{h} middle={a[MIDDLE]:4d}")
            print(f"  t={time.time() - t0:3.1f}s  " + "   ".join(line))
            time.sleep(0.25)
        if args.back:
            input("\nPress Enter to return the middle finger to where it started...")
            for h in hands:
                target = [-1] * 6
                target[MIDDLE] = start[h][MIDDLE]
                write_six(ser[h], ANGLE_SET, target, f"{h} angle back")
            time.sleep(3.0)
    except KeyboardInterrupt:
        print("\nStopped. (The hand holds its last position by itself.)")

    print("End positions:")
    for h in hands:
        show(h, read_angles(ser[h]))
    return 0


if __name__ == "__main__":
    sys.exit(main())