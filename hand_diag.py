#!/usr/bin/env python3
"""
hand_diag.py - check why a finger does not move (Inspire RH56DFQ). Default: READ ONLY.

    PYTHONPATH=~/pyserial-3.5-py2.py3-none-any.whl ~/miniconda3/envs/tv/bin/python hand_diag.py
        reads both hands: angle, force, current, error, status, temperature per finger
    ... hand_diag.py --clear left       clears the error flags of the left hand (writes 1 to CLEAR_ERROR)
    ... hand_diag.py --move left        moves ONLY the thumb rotation of that hand to 500 and back to 1000
                                        (slow, force limit 300 g) and prints how it moves

Register addresses: check them against the manual's register table before using --clear.
Needs hand_test.py in the same folder.
"""
import argparse
import struct
import time

import serial

import hand_test as hand

FORCE_ACT, CURRENT = 1582, 1594          # 6 x int16
ERROR, STATUS, TEMP = 1606, 1612, 1618   # 6 x 1 byte
CLEAR_ERROR = 1004                       # write 1 -> clears the error flags
THUMB_ROT = 5


def read_shorts(ser, address):
    ser.reset_input_buffer()
    ser.write(hand.read_frame(address, 12))
    reply = ser.read(20)
    hand.check_reply(reply, 20, f"read {address}")
    return list(struct.unpack("<6h", reply[7:19]))


def read_bytes(ser, address):
    ser.reset_input_buffer()
    ser.write(hand.read_frame(address, 6))
    reply = ser.read(14)
    hand.check_reply(reply, 14, f"read {address}")
    return list(reply[7:13])


def report(side, ser):
    print(f"\n{side} hand            " + " ".join(f"{n:>10}" for n in hand.FINGERS))
    rows = [("angle (0..1000)", read_shorts(ser, hand.ANGLE_ACT)),
            ("force (g)", read_shorts(ser, FORCE_ACT)),
            ("current (mA)", read_shorts(ser, CURRENT)),
            ("ERROR", read_bytes(ser, ERROR)),
            ("status", read_bytes(ser, STATUS)),
            ("temperature (C)", read_bytes(ser, TEMP))]
    for name, vals in rows:
        print(f"  {name:<16}" + " ".join(f"{v:>10}" for v in vals))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--clear", choices=["left", "right"])
    p.add_argument("--move", choices=["left", "right"])
    a = p.parse_args()
    hands = {s: serial.Serial(hand.PORTS[s], 115200, timeout=0.1) for s in ("left", "right")}

    if a.clear:
        ser = hands[a.clear]
        ser.reset_input_buffer()
        ser.write(hand.write_frame(CLEAR_ERROR, [1]))
        hand.check_reply(ser.read(9), 9, "clear error")
        print(f"cleared the error flags of the {a.clear} hand")
        time.sleep(0.5)

    if a.move:
        ser = hands[a.move]
        hand.write_six(ser, hand.FORCE_SET, [300] * 6, "force")
        hand.write_six(ser, hand.SPEED_SET, [300] * 6, "speed")
        for target in (500, 1000):
            six = [-1] * 6
            six[THUMB_ROT] = target
            hand.write_six(ser, hand.ANGLE_SET, six, "angle")
            print(f"\nthumb rotation -> {target}")
            for _ in range(10):
                time.sleep(0.2)
                print(f"  angle {read_shorts(ser, hand.ANGLE_ACT)[THUMB_ROT]:5d}   "
                      f"current {read_shorts(ser, CURRENT)[THUMB_ROT]:5d} mA   "
                      f"error {read_bytes(ser, ERROR)[THUMB_ROT]}")

    for s, ser in hands.items():
        report(s, ser)


if __name__ == "__main__":
    main()
