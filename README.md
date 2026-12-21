# G1 + GMH15 fixed hand pose

Holds a fixed pose on both PaXini GMH15 hands while the G1 is driven with the gamepad. Controlled from a Mac.

| Hand | Connection to the G1 (PC2) | Port |
|---|---|---|
| Left | RS485, PL2303 USB adapter | `/dev/ttyUSB0` |
| Right | USB | `/dev/ttyACM0` |

- `mac/`: runs on the Mac. `hands` sends commands and has the keyboard console, `g1_git` updates the G1.
- `g1/`: runs on the G1. One background process per hand keeps the pose; also the SDK setup and RS485 driver.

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

Then on the G1. The zip is only needed if the SDK is not in `~/gmh15` yet:

```bash
~/paxini_gmh15_ctrl/g1/setup.sh ~/"SDK for Ubuntu22.04 aarch64.zip"
```

Later updates, on the Mac: `git pull && mac/g1_git pull`

## Run

On the Mac:

```bash
mac/hands start    # connect, no motion
mac/hands init     # home both hands, fingers move; once after every hand power-up
mac/hands          # console: g grip, o then y open, ] tighter, [ looser, q quit
mac/hands stop     # when done, hands open
```

The hands keep their pose when the console is closed or the Mac disconnects.
The pose and the current limit (grip force) are in `g1/config.json`; restart with `stop` and `start` after changing the limit.
