# Gamepad driving (pi-tv-hub)

`pad_drive.py` drives the car with a Bluetooth gamepad paired to the car's own Pi (tested: CX-9116 in X-input
mode, which shows up as "Xbox Wireless Controller"; pair it while it's off the charger). Layout:

| Control | Does |
|---|---|
| Left stick | forward / back and strafe (mecanum); the direction is exactly where it points |
| Right stick left / right | turn the car, analog |
| Right stick up / down | tilt the camera |
| LT / RT | pan the head left / right, analog |
| Y (DS4: Triangle) or R3 | head straight ahead |
| LB / RB | gear down / up (40 / 70 / 100 % of what the server allows) |
| A | horn |
| Start / Select | drive / park (it starts parked when the pad connects) |

Power follows a curve (`CURVE`): fine control early, full only at the end of the travel, with a floor
(`MIN_WHEEL`) so every moving wheel actually turns. The stick's square reporting is mapped back to a circle and
snapped to straight lines within `SNAP_DEG`; strafing gets up to `STRAFE_BOOST` more power (mecanum rollers slip
sideways).

A second input: pi-tv-hub's Robot Car mode sends the hub's DualShock 4 state over UDP :5010 (accepted only from
`PAD_REMOTE_FROM`, the hub), in the same codes. Whichever pad was used last drives; the hub's input counts as
released if its packets stop for 0.35 s.

pad_drive restarts itself when this file changes (while parked or with no pad), and the server (`Code/Server`)
restarts itself when its code changes and nobody is connected, so updates don't need a manual restart.

Video: the server streams the camera with the Pi's hardware JPEG encoder at `FREENOVE_STREAM_SIZE` (1920x1080 in
the unit here, about 29 fps and 23 Mbit/s); `Code/Server/stream_size.txt` overrides it per viewer without a
restart. It holds the server's one command connection only while the
pad is connected and turns on the server's watchdog, so the car stops if the pad, this program or the link dies.

Install (on the car):

    cd /home/pitvhub/freenove-car/Code/Pad
    sudo cp freenove-car.service freenove-pad.service /etc/systemd/system/
    sudo systemctl daemon-reload && sudo systemctl enable --now freenove-car freenove-pad
