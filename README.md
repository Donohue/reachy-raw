# reachy-raw

Utilities to access [Reachy Mini](https://www.pollen-robotics.com/reachy-mini/)'s motors and sensors as close to the source as possible, without support from the daemon or SDK.

Each script talks to the hardware directly: Dynamixel packets over the serial bus, libcamera through GStreamer, ALSA for the microphone, USB control transfers for the audio chip. They're small, self-contained, and meant to be read as much as run: a map of what the daemon and SDK are doing underneath.

## What's here

| Path | Runs on | What it does |
|---|---|---|
| `motors/positions.py` | robot | Prints every motor's position once a second, read straight off `/dev/ttyAMA3`. |
| `motors/teleop.py` | robot | Keyboard teleop for the head, body and antennas. Speaks Dynamixel Protocol 2.0 itself and solves the head's Stewart-platform inverse kinematics in numpy. |
| `camera/snap.sh` | your computer | Takes a photo on the robot (JPEG + raw DNG) and copies it here. |
| `camera/record.sh [seconds]` | your computer | Records a video clip on the robot and copies it here as `.mp4`. |
| `camera/stream.py` | robot | Live MJPEG stream from libcamera, viewable in any browser on port 8081. |
| `microphone/record.sh [seconds]` | your computer | Records a 16 kHz stereo `.wav` from the robot's mic and copies it here. |
| `microphone/listen.py` | robot | Live level meter, plus the sound's direction of arrival and speech detection read from the XMOS XVF3800 audio chip over USB. |

Scripts that run on your computer save into `output/` (override with `REACHY_CAPTURES=/some/dir`) and reach the robot over SSH as `pollen@reachy-mini.local` (override with `REACHY_HOST=192.168.1.102`).

## Requirements

- A Reachy Mini (built and tested on the Wireless version, a Raspberry Pi CM4).
- On your computer: `ssh`/`scp`, and `ffmpeg` if you want `.mp4` from `camera/record.sh` (`brew install ffmpeg`).
- On the robot: nothing to install. The Python scripts use what's already in the robot's apps venv (`pyserial`, `numpy`, `pyusb`, GStreamer bindings), so run them with `/venvs/apps_venv/bin/python`.

## The daemon

Only one program can own a piece of hardware at a time, and normally that's Pollen's `reachy-mini-daemon`.

- **Motors**: stop the daemon first. `motors/teleop.py` refuses to start while it's running.

  ```sh
  sudo systemctl stop reachy-mini-daemon
  sudo /venvs/apps_venv/bin/python teleop.py
  sudo systemctl start reachy-mini-daemon
  ```

- **Camera and microphone**: the shell scripts and `microphone/listen.py` borrow the hardware from a running daemon (`POST /api/media/release`) and give it back when they exit (`/api/media/acquire`). `camera/stream.py` expects the daemon to be stopped.

## Running a script on the robot

```sh
scp motors/teleop.py pollen@reachy-mini.local:
ssh -t pollen@reachy-mini.local
sudo systemctl stop reachy-mini-daemon
sudo /venvs/apps_venv/bin/python teleop.py
```

## Hardware notes

- **Motors**: Dynamixel servos on `/dev/ttyAMA3` at 1 Mbaud. IDs: 10 body, 11–16 head (Stewart platform), 17 right antenna, 18 left antenna. Position units are 4096 per turn, centred on 2048.
- **Camera**: Raspberry Pi camera via libcamera (`rpicam-still`, `rpicam-vid`, or `libcamerasrc` in GStreamer). The CM4 encodes H.264 and JPEG in hardware.
- **Microphone**: a USB card ("Reachy Mini Audio", `38fb:1001`) built on the XMOS XVF3800. ALSA `hw:0,0`, 16 kHz stereo S16_LE only, already beamformed and echo-cancelled by the chip.

## Caution

These scripts bypass the daemon's safety checks. `motors/teleop.py` keeps conservative limits and checks every head pose against the motors' raw limits, but you are driving the motors directly: keep a hand near the robot the first time.

## Credits

Head geometry and the IK solution in `motors/teleop.py` are ported from Pollen Robotics' [reachy_mini](https://github.com/pollen-robotics/reachy_mini); the audio chip's control commands follow its `audio_control_utils.py`. This project isn't affiliated with Pollen Robotics.

## License

[MIT](LICENSE)
