# G1 + GMH15 fixed hand pose

Holds a fixed pose on both PaXini GMH15 hands while the G1 is driven with the gamepad. Controlled from a Mac.

| Hand | Connection to the G1 (PC2) | Port |
|---|---|---|
| Left | RS485, PL2303 USB adapter | `/dev/ttyUSB0` |
| Right | USB | `/dev/ttyACM0` |

## Setup

Mac:

```bash
git clone git@github.com:tz61/g1-gmh15-carry.git && cd g1-gmh15-carry
```

The Mac must be on the same network as the G1 and able to `ssh` to it without a password. Addresses are in `hosts`.

G1 (it has no internet, so clone through the Mac; run this on the Mac):

```bash
./g1_git clone
```

Then on the G1. The zip is only needed if the SDK is not in `~/gmh15` yet:

```bash
cd ~/paxini_gmh15_ctrl && ./setup_g1.sh ~/"SDK for Ubuntu22.04 aarch64.zip"
```

Later updates, on the Mac: `git pull && ./g1_git pull`

## Run

On the Mac:

```bash
./hands start    # connect, no motion
./hands init     # home both hands, fingers move; once after every hand power-up
./hands          # console: g grip, o then y open, ] tighter, [ looser, q quit
./hands stop     # when done, hands open
```

The hands keep their pose when the console is closed or the Mac disconnects.
The pose and the current limit (grip force) are in `config.json`; restart with `stop` and `start` after changing the limit.
