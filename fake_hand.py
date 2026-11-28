#!/usr/bin/env python3
"""
fake_hand.py - a pretend Inspire hand on your LAPTOP, for practising hand code without the robot.

It creates a pseudo serial port (a "pty": a pair of connected virtual serial ports) and answers
the same EB 90 frames the real RH56DFQ answers: reads of ANGLE_ACT (1546) and writes to
ANGLE_SET (1486), FORCE_SET (1498), SPEED_SET (1522). Fingers move towards their target at a
speed set by SPEED_SET, like the real hand (roughly, not exactly).

Run it in one terminal:   python3 fake_hand.py
It prints a port name like /dev/pts/5. Use that port in your own script, e.g.
    python3 hand_test.py --hand left --port /dev/pts/5
Ctrl+C stops the fake hand.
"""
import os
import struct
import threading
import time
import tty

ANGLE_SET, FORCE_SET, SPEED_SET, ANGLE_ACT = 1486, 1498, 1522, 1546
FINGERS = ["pinky", "ring", "middle", "index", "thumb_bend", "thumb_rot"]

state = {"act": [1000.0] * 6, "set": [1000] * 6, "speed": [1000] * 6, "force": [300] * 6}
lock = threading.Lock()


def checksum(frame):
    return sum(frame[2:]) & 0xFF


def reply(fd, payload):
    frame = [0x90, 0xEB] + payload
    os.write(fd, bytes(frame + [checksum(frame)]))


def handle(fd, frame):
    hand_id, cmd = frame[2], frame[4]
    lo, hi = frame[5], frame[6]
    address = lo | hi << 8
    if checksum(frame[:-1]) != frame[-1]:
        print("  ! bad checksum, ignored:", bytes(frame).hex(" "))
        return
    if cmd == 0x11:                                    # read
        count = frame[7]
        with lock:
            values = [int(round(a)) for a in state["act"]]
        data = struct.pack("<6h", *values)[:count] if address == ANGLE_ACT else bytes(count)
        reply(fd, [hand_id, 3 + len(data), 0x11, lo, hi] + list(data))
    elif cmd == 0x12:                                  # write
        values = list(struct.unpack("<6h", bytes(frame[7:-1])))
        with lock:
            if address == ANGLE_SET:
                state["set"] = [v if v >= 0 else s for v, s in zip(values, state["set"])]
            elif address == SPEED_SET:
                state["speed"] = values
            elif address == FORCE_SET:
                state["force"] = values
        names = {ANGLE_SET: "ANGLE_SET", SPEED_SET: "SPEED_SET", FORCE_SET: "FORCE_SET"}
        print(f"  write {names.get(address, address)}: {values}")
        reply(fd, [hand_id, 4, 0x12, lo, hi, 1])


def move_fingers():
    while True:
        time.sleep(0.02)
        with lock:
            for i in range(6):
                step = max(1, state["speed"][i]) * 0.02 * 2.0      # rough: 1000 speed = 2000/s
                err = state["set"][i] - state["act"][i]
                state["act"][i] += max(-step, min(step, err))


def main():
    master, slave = os.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    print("Fake hand ready on", os.ttyname(slave), " (Ctrl+C to stop)")
    threading.Thread(target=move_fingers, daemon=True).start()
    buf = b""
    try:
        while True:
            buf += os.read(master, 256)
            while len(buf) >= 2 and buf[:2] != b"\xeb\x90":
                buf = buf[1:]                                   # resync on garbage
            while len(buf) >= 5:
                total = 5 + buf[3]
                if len(buf) < total:
                    break
                handle(master, list(buf[:total]))
                buf = buf[total:]
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
