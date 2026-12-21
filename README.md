# G1 + GMH15 fixed hand pose

Raises the G1's arms and holds a fixed pose on both PaXini GMH15 hands while the G1 is driven with the gamepad.
Controlled from a Mac. The G1 stays in its stock walking mode (R1+X or R1+Y), not in debug mode.

| Hand | Connection to the G1 (PC2) | Port |
|---|---|---|
| Left | RS485, PL2303 USB adapter | `/dev/ttyUSB0` |
| Right | USB | `/dev/ttyACM0` |

- `mac/`: runs on the Mac. `hands` sends commands and has the keyboard console, `g1_git` updates the G1.
- `g1/`: runs on the G1. Background processes keep the pose: one per hand, one for the arms (`arm_sdk`). Also the setup.

## Setup

Mac:

```bash
git clone git@github.com:tz61/g1-gmh15-carry.git && cd g1-gmh15-carry
```

The Mac must be on the same network as the G1 and able to `ssh` to it without a password. Addresses are in `mac/hosts`.

G1 (it has no internet, so clone through the Mac; run this on the Mac):

```bash
mac/g1_git clone
```

Then on the G1. The zip is only needed if the SDK is not in `~/gmh15` yet. The PaXini DexHandSDK is not in this repo:
download "SDK for Ubuntu22.04 aarch64.zip" from https://paxini.com/us/developer with the serial number of a hand (on the
hand, or `getDeviceSN` in the SDK), and copy it to the G1:

```bash
~/paxini_gmh15_ctrl/g1/setup.sh ~/"SDK for Ubuntu22.04 aarch64.zip"
```

Later updates, on the Mac: `git pull && mac/g1_git pull`

## Run

On the Mac:

```bash
mac/hands start    # connect, no motion
mac/hands raise    # arms to the low point, palms up under the table; before init, the thumbs are next to the legs
mac/hands init     # home both hands, fingers move; once after every hand power-up
mac/hands grip     # hands close to the saved grasp and hold; open lets go
mac/hands lift     # 13 cm up from the low point; raise goes back down to it
mac/hands lower    # arms down to the sides; hands must be open
mac/hands          # console: g grip, o open, u low point, l lift, d down to the sides, q quit
mac/hands stop     # when done: hands open, arms down
```

Teach the grasp, after `init` and with the arms up. Each hand has its own, stored in `g1/grasp.json`:

```bash
mac/hands relax    # motors off, now shape the fingers by hand
mac/hands save     # stores the shape and holds it; then try open and grip
```

Record (any time after `start`; the robot keeps recording when the Mac disconnects):

```bash
mac/record start [name]
mac/record stop            # also copies the record to records/ on the Mac
mac/record view            # opens the latest one as a page with a time slider
mac/record replay          # replays its motion in MuJoCo; --video writes replay.mp4 instead
```

`replay` needs MuJoCo and a G1 model (`MUJOCO_BIN`, `G1_MODEL`; by default from `~/g1-hardware`) and the hand model from the
SDK's deb, `usr/share/dexhandsdk/config/force_ctl/DexH15_*_urdf_C/DexH15_*_urdf`, copied to `models/hand/`.

One folder per record: `robot.csv` (100 Hz: all 29 joints with angle, speed, torque, temperatures, voltage and command, both
IMUs, odometry, battery, mode, remote), `left_hand.csv` and `right_hand.csv` (30 Hz: 327 tactile points, force and temperature
per finger, joints, motors), `meta.json` (units, rows). The column `time` is the same clock in all files.

Arms and hands keep their pose when the console is closed or the Mac disconnects. L2+B on the gamepad (damping) also
releases the arms.
Current limit (grip force), arm path and lift point are in `g1/config.json`; restart with `stop` and `start` after changing
the limit.
