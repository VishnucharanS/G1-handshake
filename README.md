# G1 Handshake

A safe, self-starting handshake behaviour for the **Unitree G1 EDU** humanoid (29 DoF) with **Inspire RH56DFQ** dexterous hands.

Press **L1 + Up** on the remote while the robot stands. The robot then:

1. holds out its right hand;
2. waits for someone to take it;
3. grips gently and says *"Congratulations!"*;
4. shakes;
5. lets go;
6. waits until the person has stepped back;
7. lowers its arm and hands the arm back to Unitree's controller.

It was built for a university event, where it ran on the robot at boot without a laptop attached.

> 🎥 Video: *coming soon*

---

## How it works

```
L1+Up (robot standing, running mode)
  │
  ├─ take over arms + waist from Unitree's controller (arm_sdk, short weight fade,
  │  starting from the torque Unitree was already holding with)
  ├─ right arm out to the side, then forward (around the body, away from the leg)
  ├─ wait for a touch  ── finger force rises  OR  the arm gets pushed
  │                       (nobody within WAIT_TOUCH s → arm goes down)
  ├─ play sound + close fingers with a force limit (each finger stops at GRIP_FORCE_G)
  ├─ shake: sine wave on the elbow, fading in and out
  ├─ open the hand, wait until nobody touches for GONE_QUIET s
  ├─ lower the arm slowly, let it settle
  └─ fade the weight back → Unitree's controller has the arms again
```

The legs and balance stay with Unitree's own controller the whole time. The script only commands the waist and arms, through `rt/arm_sdk`.

Touch is detected two ways:
- **finger force:** the hand's built-in force sensors;
- **arm push:** how far the arm is pushed away from its commanded position.

So it reacts both to someone grabbing the fingers and to someone pressing against the palm.

## Safety design

| Situation | What happens |
|---|---|
| **L1 + Down** pressed | Abort: the hand opens, the arm goes down slowly, control goes back to Unitree |
| A joystick is moved during a handshake | Same abort, so walking always wins |
| Robot leaves running mode (e.g. damping) | Abort |
| No state messages from the robot for 0.25 s | Watchdog stop |
| Nobody takes the hand | Arm goes down after `WAIT_TOUCH` s |
| Person still holding after release | The arm waits until nobody has touched it for `GONE_QUIET` s, lowering slowly |
| Script crashes (e.g. hand cable loose) | The arm is handed back to Unitree; the autostart loop restarts the script |
| Start combo pressed in a wrong mode | Ignored |

More rules:
- The arm always moves **around the body** (out to the side first), so it never sweeps across the leg.
- Grip force is limited **per finger**.
- Gains are kept moderate.
- Only button combinations that Unitree doesn't use are taken.

## Controls

| Combo | Action |
|---|---|
| **L1 + Up** | Start a handshake (only in running mode, R2+A) |
| **L1 + Down** | Abort |
| Any joystick | Abort |

## Files

| File | Purpose |
|---|---|
| `handshake.py` | The behaviour: state machine, arm motion, touch detection, grip, sound, safety |
| `hand_test.py` | Minimal Modbus-RTU driver for the Inspire hands over serial (read angles/forces, write angle/force/speed) |
| `hand_diag.py` | Read-only hand diagnostics (angle, force, current, error, status, temperature per finger); can clear error flags |
| `pose_teach.py` | Records arm poses (robot in zero torque on the gantry, arms moved by hand) and finger poses |
| `fake_hand.py` | Fake Inspire hand on a virtual serial port, for testing in simulation |
| `get_mode.py` | Prints the robot's current locomotion mode (FSM id) |
| `start_handshake.sh` | Autostart wrapper: runs the script as the normal user with the DDS environment, restarts it if it exits, logs to `handshake.log` |

## Setup

**Robot:** Unitree G1 EDU, 29 DoF, Inspire RH56DFQ hands on serial (`/dev/ttyUSB1` left, `/dev/ttyUSB2` right). Run it on the robot's development computer (Jetson Orin NX).

**Software:**
- [`unitree_sdk2_python`](https://github.com/unitreerobotics/unitree_sdk2_python) (with CycloneDDS);
- `pyserial`.

The robot's development computer already has the SDK in a conda env.

**Run by hand** (robot standing in running mode, on a gantry for the first tests):
```bash
python handshake.py
```

**Run at boot**:
```bash
sudo crontab -e
# add:
@reboot /home/unitree/start_handshake.sh
```
Remove the line again when you're done (`sudo crontab -r` if it was the only one).

### Try it in simulation
Run it with [`unitree_mujoco`](https://github.com/unitreerobotics/unitree_mujoco) and the fake hand:
```bash
python3 fake_hand.py                                  # prints a port like /dev/pts/5
python3 handshake.py --sim --hand-port /dev/pts/5     # keys + Enter: r start, t touch, x abort
```

### Sound
The sound is optional: if it fails, the handshake still works. It uses the G1's built-in speaker through `AudioClient.PlayStream` from the SDK. The file must be **16 kHz, mono, 16-bit PCM, without metadata**:
```bash
ffmpeg -i input.mp3 -ar 16000 -ac 1 -sample_fmt s16 -map_metadata -1 -fflags +bitexact -af "volume=6dB" congrats.wav
```
The sound file isn't in this repo. Use your own.

## Tuning parameters

All of these are constants at the top of `handshake.py`.

| Parameter | Meaning |
|---|---|
| `HANDSHAKE_POSE`, `VIA_POSE` | Where the hand ends up, and the waypoint used to get there around the body |
| `RAISE_TIME`, `LOWER_TIME` | Speed of the arm going up and down |
| `HAND_GRIP`, `GRIP_FORCE_G`, `HAND_SPEED` | Finger targets, force limit per finger, closing speed |
| `FORCE_TOUCH`, `ARM_TOUCH` | How much finger force or arm push counts as a touch |
| `GONE_FORCE`, `GONE_ARM`, `GONE_QUIET` | When the person counts as gone after release |
| `WAIT_TOUCH`, `WAIT_GONE` | Timeouts |
| `SHAKE_CYCLES`, `SHAKE_HZ`, `SHAKE_AMPLITUDE` | The shake itself |
| `WEIGHT_FADE_OUT`, `GIVE_BACK_TAIL` | How control is handed back to Unitree (tested on the robot) |

## Known limitations / lessons learned

- **Running mode only.** In running mode (R2+A) the robot doesn't walk while the arms are held, so the handshake is done standing.
- **Force-sensor offsets.** If a finger sensor reads high at rest, that finger stops closing early. The grip still works with the other fingers. The fix is a sensor recalibration, not code.
- **Check the hand cables.** A loose hand cable made every serial read fail at one event. Reseat the cables before a demo.
- **Hand-back timing.** Fading the weight back too slowly made the legs step. Short fades, followed by a tail of weight-0 messages, worked reliably.

## Acknowledgements

Built on Unitree's [`unitree_sdk2_python`](https://github.com/unitreerobotics/unitree_sdk2_python). Hand register addresses are from the Inspire RH56DFQ manual.
