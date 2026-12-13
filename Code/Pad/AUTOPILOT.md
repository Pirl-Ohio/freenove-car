# Autopilot plan: "go to what the head is looking at"

Goal: centre the head on something, press a button, and the car drives there by itself, going around obstacles
and over rug edges. Any stick input hands control straight back.

## What the car has to work with
- **Camera:** IMX500 AI camera on the pan/tilt head. It can run object detection *on the sensor* (the
  `imx500-all` model pack is installed), so recognising objects costs the Pi 4 almost nothing.
- **Ultrasonic distance sensor** on the head, pointing where the camera points.
- **Mecanum wheels:** it can strafe, which makes side-stepping obstacles easy.
- **No wheel encoders or IMU:** no odometry. It steers by what it sees; distances are only estimates from time
  and power. (The planned ceiling camera with markers would add real positions later.)

## Architecture
- The autopilot lives in `pad_drive.py`. It drives through the same server connection and watchdog as the pads,
  so manual control can take over instantly, and the car stops if the program dies.
- It needs camera frames for itself (the hub uses the server's one video connection), so the server gets a
  small local feed (e.g. 320x240 at about 10 fps, on a local socket) alongside the main stream, plus the
  IMX500's detections for each frame.
- Distances come from the server (`CMD_SONIC`), with the head pointed where the autopilot needs it.

## Controls
- **Square** on the DS4 (**X** on the car pad): go to what the head is centred on.
- **Circle** (**B**), or any stick or trigger movement: cancel, back to manual.
- On the TV: a crosshair while aiming, and a status line (target, distance, what it's doing).

## Stages
0. **Checks:** IMX500 detection alongside the 1080p stream; OpenCV; ultrasonic read rate; CPU headroom.
1. **Aim and go.** On Square it records the target: the bearing (head pan angle relative to the body), the
   detected object under the crosshair if any (type and box), and an image patch to track. It turns the body
   toward the bearing while counter-rotating the head to keep the target in view, then drives forward,
   steering to keep the target centred (visual servoing). It stops when the target fills the view or the
   ultrasonic reads about 25 cm. It gives up and stops if the target is lost for a few seconds.
2. **Obstacles.** If the ultrasonic reads something close on the way, it stops, sweeps the head left and right
   to measure gaps, strafes into the clearest one until the path ahead is clear, then turns the head back to
   find the target (bearing memory, detection or tracker) and carries on.
3. **Rug edges.** Every few seconds it glances down at the floor ahead. A long, straight edge across the lower
   part of the image, with the level ultrasonic seeing nothing there, is a "low step": it lines up square to
   the edge and charges it with a short burst of higher power, then checks it got over. Tuning needs sample
   images of the real rugs, so stage 1 saves floor snapshots as it drives.

## Safety
- Low speed limits by default; full stop below a set distance no matter what the plan says.
- The watchdog stays on: if the autopilot loop stalls, the car stops.
- A low battery (under about 7.0 V) blocks the autopilot: sagging cells can reset the Pi mid-manoeuvre.
