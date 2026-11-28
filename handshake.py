#!/usr/bin/env python3
"""
handshake.py - right-arm handshake for the Unitree G1 with the Inspire RH56DFQ hand.

One button does everything (robot in running mode, Unitree's controller balancing):
  START_COMBO (L1+Up): take over arms + waist -> right arm out (around the body), hand open
      -> wait for a touch (finger force or a push on the arm; also counted on the way up)
      -> grip -> shake -> open -> wait until nobody touches for GONE_QUIET s
      -> arm back down (around the body) -> give arms + waist back to Unitree.
  ABORT_COMBO (L1+Down) or a moved joystick: stop at once (hand opens, arm goes down).
  Only works in running mode (RUN_FSM); leaving running mode during a handshake also stops it.

Robot (run ON the robot's computer, inside tmux):
  PYTHONPATH=~/pyserial-3.5-py2.py3-none-any.whl ~/miniconda3/envs/tv/bin/python handshake.py
Simulator (laptop: unitree_mujoco + `python3 fake_hand.py`, which prints a /dev/pts/N port):
  python3 handshake.py --sim --hand-port /dev/pts/N     keys + Enter: r start, t touch, x abort
Needs hand_test.py (the hand's serial protocol) in the same folder.
"""
import argparse
import json
import math
import queue
import struct
import sys
import threading
import time

import serial
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.g1.loco import g1_loco_api as loco_api

import hand_test as hand


try:                                          # sound (optional: if this fails, no sound, handshake still works)
    sys.path.insert(0, "/home/unitree/unitree_sdk2_python/example/g1/audio")
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    from wav import read_wav
except Exception as _e:
    AudioClient = None
    print("no sound:", _e)

SOUND_FILE = "/home/unitree/congrats.wav"

# ======================= SETTINGS =======================
# --- remote ---
START_COMBO = ("L1", "Up")            # not used by Unitree (checked on the card and the robot)
ABORT_COMBO = ("L1", "Down")          # the only button accepted while a handshake runs
STICK_ABORT = True                    # a moved joystick during a handshake = abort
STICK_LIMIT = 0.2
RUN_FSM = {802}                       # running mode (0 zero torque, 1 damping, 4 locked standing)

# --- joints (DDS motor index) ---
WAIST = [12, 13, 14]
ARM = list(range(15, 29))
HELD = WAIST + ARM                    # everything this script holds; the legs stay with Unitree
RIGHT_ARM = list(range(22, 29))
RIGHT_ELBOW = 25
WEIGHT_SLOT = 29                      # arm_sdk: motor_cmd[29].q = weight (0 Unitree ... 1 us)

# --- stiffness ---
WAIST_KP, WAIST_KD = 300.0, 5.0
SHOULDER_ELBOW = [15, 16, 17, 18, 22, 23, 24, 25]
SHOULDER_ELBOW_KP, SHOULDER_ELBOW_KD = 120.0, 2.5
WRIST_KP, WRIST_KD = 60.0, 1.5
GRAVITY_FF = True                     # start with the exact torque Unitree was holding with

# --- timing ---
WEIGHT_FADE = 0.1                     # s, take-over; must be short: arm_sdk messages make Unitree let go at once
WEIGHT_FADE_OUT = 0.4                 # s, hand-back. Experiment: try 1.0 if the arm dips after the hand-back
GIVE_BACK_TAIL = 0.4                 # s of weight-0 messages after the hand-back. Experiment: try 1.0
RAISE_TIME = 1.1                      # s
LOWER_TIME = 2.5                      # s; slow, so someone still holding notices in time
SETTLE_BEFORE_GIVE_BACK = 0.6         # s; arm fully still before Unitree takes it back
STATE_TIMEOUT = 0.25                  # s; watchdog on the robot's state messages

# --- poses (rad) ---
HANDSHAKE_POSE = {22: -0.35, 23: -0.15, 24: 0.0, 25: 0.05, 26: 0.0, 27: 0.0, 28: 0.0}
VIA_POSE = {22: -0.25, 23: -0.40}     # on the way: out to the side, away from body and leg

# --- shake ---
SHAKE_CYCLES, SHAKE_HZ, SHAKE_AMPLITUDE = 3, 1.5, 0.15

# --- hand (0 closed ... 1000 open; pinky, ring, middle, index, thumb bend, thumb rotation) ---
HAND_OPEN = [1000] * 6
HAND_GRIP = [550, 600, 650, 700, 350, 400]
GRIP_FORCE_G = 150                    # each finger stops closing at this force
HAND_SPEED = 500
FORCE_ACT = 1582                      # register: measured finger forces (6 x int16, grams)

# --- touch detection ---
FORCE_TOUCH = 80                      # g above resting = a touch (start)
ARM_TOUCH = 0.04                      # rad the arm is pushed = a touch (start; palm touches)
GONE_FORCE = 20                       # g: more sensitive "still there" check after opening
GONE_ARM = 0.02                       # rad
WAIT_TOUCH = 10.0                     # s; nobody comes -> arm goes down
GONE_QUIET = 0.5                      # s of continuous "nobody touching" before going down
WAIT_GONE = 15.0                      # s; max wait after opening

KEYS = {"r": "start", "t": "touch", "x": "abort"}       # --sim only


class Abort(Exception):
    pass


# ======================= REMOTE =======================
BUTTONS_1 = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F3"]
BUTTONS_2 = ["A", "B", "X", "Y", "Up", "Right", "Down", "Left"]


def buttons_from(remote):
    """Pressed button names from LowState_.wireless_remote (Unitree's wireless_controller layout)."""
    b1, b2 = remote[2], remote[3]
    return ({n for i, n in enumerate(BUTTONS_1) if b1 >> i & 1} |
            {n for i, n in enumerate(BUTTONS_2) if b2 >> i & 1})


def sticks_from(remote):
    """Joystick positions lx, rx, ry, ly (each -1..1)."""
    data = bytes(remote)
    return [struct.unpack("<f", data[o:o + 4])[0] for o in (4, 8, 12, 20)]


# ======================= ROBOT =======================
class Robot:
    def __init__(self, sim, hand_port):
        self.sim = sim
        self.events = queue.Queue()
        self.state = None                    # (time received, 29 joint angles)
        self.tau = [0.0] * 29                # torques the motors report
        self.prev_combos = set()
        self.active = False                  # a handshake is running
        self.touch_flag = False              # --sim: "t" was pressed
        self.weight = 0.0
        self.tau_ff = [0.0] * 29
        self.loco = None
        self.next_mode_check = 0.0

        ChannelFactoryInitialize(1, "lo") if sim else ChannelFactoryInitialize(0, "eth0")
        self.pub = ChannelPublisher("rt/lowcmd" if sim else "rt/arm_sdk", LowCmd_)
        self.pub.Init()
        self.dt = 0.004 if sim else 0.02
        self.sub = ChannelSubscriber("rt/lowstate", LowState_)
        self.sub.Init(self._on_state, 10)
        self.cmd = unitree_hg_msg_dds__LowCmd_()
        self.crc = CRC()
        self.hand = serial.Serial(hand_port, 115200, timeout=0.1)
        if sim:
            threading.Thread(target=self._keyboard, daemon=True).start()
        else:
            self.loco = LocoClient()
            self.loco.SetTimeout(1.0)
            self.loco.Init()

    # ---- background: state and remote ----
    def _on_state(self, msg):
        self.state = (time.monotonic(), [msg.motor_state[i].q for i in range(29)])
        self.tau = [msg.motor_state[i].tau_est for i in range(29)]
        if self.sim:
            return
        pressed = buttons_from(msg.wireless_remote)
        combos = {"start": START_COMBO, "abort": ABORT_COMBO}
        down = {n for n, c in combos.items() if all(b in pressed for b in c)}
        for name in down - self.prev_combos:            # only the moment a combo goes down
            print(f"[remote] {'+'.join(combos[name])} -> {name}")
            if name == "abort" or not self.active:      # while running: abort only
                self.events.put(name)
        self.prev_combos = down
        if self.active and STICK_ABORT and max(abs(v) for v in sticks_from(msg.wireless_remote)) > STICK_LIMIT:
            self.events.put("abort")

    def _keyboard(self):
        while True:
            try:
                key = input().strip().lower()
            except EOFError:
                self.events.put("abort")
                return
            if key in KEYS:
                self.events.put(KEYS[key])

    # ---- mode ----
    def fsm(self):
        """Unitree's mode number, or None if the read fails."""
        code, data = self.loco._Call(loco_api.ROBOT_API_ID_LOCO_GET_FSM_ID, json.dumps({}))
        return json.loads(data)["data"] if code == 0 else None

    def in_running_mode(self):
        for _ in range(3):                               # a read sometimes gets no answer
            f = self.fsm()
            if f is not None:
                return f in RUN_FSM, f
            time.sleep(0.1)
        return False, None

    def check_mode(self):
        """Twice a second: abort if the robot has left running mode (a failed read is ignored)."""
        if self.loco is None or time.monotonic() < self.next_mode_check:
            return
        self.next_mode_check = time.monotonic() + 0.5
        f = self.fsm()
        if f is not None and f not in RUN_FSM:
            raise Abort(f"robot mode is {f}, not running mode")

    # ---- sending ----
    def q_now(self):
        if self.state is None or time.monotonic() - self.state[0] > STATE_TIMEOUT:
            raise Abort("robot state is stale (watchdog)")
        return list(self.state[1])

    def set_targets(self, q):
        for j in HELD:
            self.cmd.motor_cmd[j].q = q[j]

    def send(self):
        scale = self.weight if self.sim else 1.0         # the simulator has no arm_sdk weight
        if not self.sim:
            self.cmd.motor_cmd[WEIGHT_SLOT].q = self.weight
        for j in HELD:
            if j in WAIST:
                kp, kd = WAIST_KP, WAIST_KD
            elif j in SHOULDER_ELBOW:
                kp, kd = SHOULDER_ELBOW_KP, SHOULDER_ELBOW_KD
            else:
                kp, kd = WRIST_KP, WRIST_KD
            self.cmd.motor_cmd[j].kp = kp * scale
            self.cmd.motor_cmd[j].kd = kd * scale
            self.cmd.motor_cmd[j].tau = self.tau_ff[j] * scale
        self.cmd.crc = self.crc.Crc(self.cmd)
        self.pub.Write(self.cmd)

    def tick(self, allow_abort=True):
        """Send once, wait one tick, check the watchdog and the abort button."""
        self.send()
        time.sleep(self.dt)
        self.q_now()
        try:
            ev = self.events.get_nowait()
        except queue.Empty:
            return
        if ev == "abort" and allow_abort:
            raise Abort("abort pressed")
        if ev == "touch":
            self.touch_flag = True

    # ---- hand ----
    def forces(self):
        self.hand.reset_input_buffer()
        self.hand.write(hand.read_frame(FORCE_ACT, 12))
        reply = self.hand.read(20)
        hand.check_reply(reply, 20, "read forces")
        return list(struct.unpack("<6h", reply[7:19]))

    def hand_to(self, target):
        hand.write_six(self.hand, hand.FORCE_SET, [GRIP_FORCE_G] * 6, "force")
        hand.write_six(self.hand, hand.SPEED_SET, [HAND_SPEED] * 6, "speed")
        hand.write_six(self.hand, hand.ANGLE_SET, target, "angle")


# ======================= MOTION =======================
def smooth(t, t0, t1):
    """0 before t0, 1 after t1, a smooth S-curve in between."""
    s = min(max((t - t0) / (t1 - t0), 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * s)


def move(r, q_from, q_to, seconds, allow_abort=True, watch_force=None):
    """Smoothly move all held joints. With watch_force (resting finger forces), returns True
    if a finger was touched on the way."""
    touched = False
    next_check = 0.0
    for i in range(int(seconds / r.dt)):
        s = smooth(i * r.dt, 0.0, seconds)
        r.set_targets([a + (b - a) * s for a, b in zip(q_from, q_to)])
        r.tick(allow_abort)
        if watch_force is not None and not touched and time.monotonic() >= next_check:
            next_check = time.monotonic() + 0.1
            rise = max(a - b for a, b in zip(r.forces(), watch_force))
            touched = rise > FORCE_TOUCH or r.touch_flag
    return touched


def hold(r, seconds):
    for _ in range(int(seconds / r.dt)):
        r.tick()


def fade_weight(r, w_from, w_to, seconds, watchdog=True):
    """Change who controls the arms: 0 = Unitree, 1 = this script."""
    n = max(1, int(seconds / r.dt))
    for i in range(n + 1):
        r.weight = w_from + (w_to - w_from) * smooth(i, 0, n)
        if watchdog:
            r.tick(allow_abort=False)
        else:
            r.send()
            time.sleep(r.dt)


def shake(r, pose):
    """Up-down shake on the right elbow: a sine wave that fades in and out."""
    total = SHAKE_CYCLES / SHAKE_HZ
    for i in range(int(total / r.dt) + 1):
        t = i * r.dt
        envelope = smooth(t, 0.0, 0.3) * (1.0 - smooth(t, total - 0.3, total))
        q = list(pose)
        q[RIGHT_ELBOW] += SHAKE_AMPLITUDE * math.sin(2 * math.pi * SHAKE_HZ * t) * envelope
        r.set_targets(q)
        r.tick()
    r.set_targets(pose)


def with_pose(base, changes):
    q = list(base)
    for j, v in changes.items():
        q[j] = v
    return q


# ======================= TOUCH =======================
def touch_signal(r, pose, base_f, base_err):
    """(finger force rise in g, arm push in rad) compared with the resting values."""
    f = r.forces()
    q = r.q_now()
    force_rise = max(a - b for a, b in zip(f, base_f))
    arm_push = max(abs((q[j] - pose[j]) - e) for j, e in zip(RIGHT_ARM, base_err))
    return force_rise, arm_push


def wait_for(r, pose, base_f, base_err, want_touch, timeout, quiet_for=0.0):
    """Hold the pose until a touch starts (want_touch) or nobody touched for quiet_for seconds."""
    t0 = time.monotonic()
    quiet_since = t0
    next_check = 0.0
    while time.monotonic() - t0 < timeout:
        r.tick()
        now = time.monotonic()
        if want_touch and r.touch_flag:
            return True
        if now < next_check:
            continue
        next_check = now + 0.1
        r.check_mode()
        force_rise, arm_push = touch_signal(r, pose, base_f, base_err)
        if want_touch:
            touching = force_rise > FORCE_TOUCH or arm_push > ARM_TOUCH
        else:
            touching = force_rise > GONE_FORCE or arm_push > GONE_ARM
        print(f"  force +{force_rise:4d} g   arm push {arm_push:.3f} rad   {'TOUCH' if touching else ''}")
        if want_touch and touching:
            return True
        if not want_touch:
            if touching:
                quiet_since = now
            elif now - quiet_since >= quiet_for:
                return True
    return False


def play_sound_async():
    """Play SOUND_FILE in the background. The handshake never waits for it; errors are only printed."""
    if AudioClient is None:
        return
    def run():
        try:
            a = AudioClient()
            a.SetTimeout(5.0)
            a.Init()
            pcm, rate, channels, ok = read_wav(SOUND_FILE)
            if not ok:
                print("sound: cannot read", SOUND_FILE)
                return
            a.PlayStream("handshake", str(int(time.time() * 1000)), bytes(pcm))
            time.sleep(len(pcm) / (rate * 2) + 0.5)   # let it finish before stopping
            a.PlayStop("handshake")
        except Exception as e:
            print("sound failed:", e)
    threading.Thread(target=run, daemon=True).start()

# ======================= THE HANDSHAKE =======================
def handshake(r, start):
    r.touch_flag = False
    r.hand_to(HAND_OPEN)
    time.sleep(0.3)                                  # Unitree still holds the arms (nothing sent yet)
    base_f = r.forces()                              # resting finger forces, before anyone is near
    if GRAVITY_FF:
        r.tau_ff = [r.tau[j] if j in HELD else 0.0 for j in range(29)]
    r.set_targets(start)                             # hold exactly where everything is
    fade_weight(r, 0.0, 1.0, WEIGHT_FADE)            # take over from Unitree

    via = with_pose(start, VIA_POSE)
    pose = with_pose(start, HANDSHAKE_POSE)
    early = move(r, start, via, RAISE_TIME / 2, watch_force=base_f)
    early = move(r, via, pose, RAISE_TIME / 2, watch_force=base_f) or early
    hold(r, 0.3)
    q = r.q_now()
    base_err = [q[j] - pose[j] for j in RIGHT_ARM]
    base_f_out = base_f if early else r.forces()     # raising shifts the resting forces a little

    if early:
        print("Touched on the way up -> grip")
        touched = True
    else:
        print("Hand out, waiting for a hand...")
        touched = wait_for(r, pose, base_f, base_err, True, WAIT_TOUCH)
        print("Touch -> grip" if touched else "Nobody came.")

    if touched:
        play_sound_async()
        r.hand_to(HAND_GRIP)
        hold(r, 0.8)
        print("Gripping. Forces:", r.forces(), " angles:", hand.read_angles(r.hand))
        shake(r, pose)
        r.hand_to(HAND_OPEN)
        hold(r, 0.8)
        print(f"Open, waiting until nobody touches for {GONE_QUIET:.0f} s...")
        wait_for(r, pose, base_f_out, base_err, False, WAIT_GONE, quiet_for=GONE_QUIET)

    move(r, pose, via, LOWER_TIME / 2)
    move(r, via, start, LOWER_TIME / 2)
    hold(r, SETTLE_BEFORE_GIVE_BACK)                 # completely still before the hand-back
    give_back(r)


def give_back(r, watchdog=True):
    """Hand arms and waist back to Unitree: fade the weight to 0, optionally keep sending weight 0."""
    fade_weight(r, r.weight, 0.0, WEIGHT_FADE_OUT, watchdog)
    r.tau_ff = [0.0] * 29
    for _ in range(int(GIVE_BACK_TAIL / r.dt)):
        r.send()
        time.sleep(r.dt)


def safe_stop(r, start):
    """After an abort or crash: open the hand, bring the arm down around the body, give back."""
    try:
        r.hand_to(HAND_OPEN)                         # never leave a hand closed on someone
    except Exception as e:
        print("could not open the hand:", e)
    if r.weight <= 0 or start is None:
        return
    try:
        via = with_pose(start, VIA_POSE)
        move(r, r.q_now(), via, LOWER_TIME / 2, allow_abort=False)
        move(r, via, start, LOWER_TIME / 2, allow_abort=False)
        hold(r, SETTLE_BEFORE_GIVE_BACK)
    except Abort:
        pass                                         # state lost: just give the arms back
    give_back(r, watchdog=False)


# ======================= MAIN =======================
def main():
    p = argparse.ArgumentParser()
    p.add_argument("--sim", action="store_true")
    p.add_argument("--hand-port", default="/dev/ttyUSB2", help="right hand serial port")
    p.add_argument("--wait-state", type=float, default=5.0,
                   help="seconds to wait for the robot's state at start (120 at boot)")
    args = p.parse_args()
    r = Robot(args.sim, args.hand_port)

    t0 = time.monotonic()
    while r.state is None:
        if time.monotonic() - t0 > args.wait_state:
            print("No rt/lowstate. Robot on? Right network?")
            return 1
        time.sleep(0.05)
    print("Hand:", hand.read_angles(r.hand))
    print("Ready.", "keys: r start, t touch, x abort (+Enter)" if args.sim else
          f"{'+'.join(START_COMBO)} = handshake, {'+'.join(ABORT_COMBO)} = abort")

    start = None
    try:
        while True:
            if r.events.get() != "start":            # nothing is sent while waiting
                continue
            if not args.sim:
                ok, f = r.in_running_mode()
                if not ok:
                    print(f"Ignored: robot mode is {f}. Handshake only in running mode {sorted(RUN_FSM)}.")
                    continue
            start = r.q_now()
            r.active = True
            handshake(r, start)
            r.active = False
            start = None
            while not r.events.empty():              # forget presses made during the handshake
                r.events.get_nowait()
            print(f"Done. {'+'.join(START_COMBO)} for the next handshake.")
    except (Abort, KeyboardInterrupt) as e:
        print("\nSTOP:", e)
    finally:
        safe_stop(r, start)
        print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
