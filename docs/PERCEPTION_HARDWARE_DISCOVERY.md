# DRISHTI — Perception Hardware Discovery

Date: 2026-12-12
Platform: Raspberry Pi 5, 4 GB RAM, Debian GNU/Linux 13 (trixie), Linux 6.18.65+rpt-rpi-2712 (aarch64)
Python: 3.13.5 (venv at `$HOME/DRISHTI/.venv`)

## Commands used to verify the devices

- `uname -a`, `cat /etc/os-release`, `python --version`, `whoami`, `groups`
- `lsusb` (no `-n` support on this build; plain `lsusb`)
- `ls -l /dev/serial/by-id/`, `/dev/serial/by-path/`, `/dev/ttyUSB*`, `/dev/ttyACM*`
- `ls -l /dev/video*`, `v4l2-ctl --list-devices`, `v4l2-ctl -d /dev/video0 --list-formats-ext`
- `dmesg -T | tail`
- `iw dev` (wireless — not part of perception)

## Detected hardware

### LiDAR — YDLIDAR X2 (2D)

| Field | Value |
|-------|-------|
| USB vendor/product | `10c4:ea60` Silicon Labs CP210x UART Bridge |
| Device (kernel) | `/dev/ttyUSB0` |
| Stable by-id path | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` -> `../../ttyUSB0` |
| Stable by-path path | `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:1:1.0-port0` -> `../../ttyUSB0` |
| Serial permissions | `crw-rw---- root dialout` (user `venom` is in `dialout` — OK) |
| dmesg identification | `CP2102 USB to UART Bridge Controller`, Silicon Labs, serial `0001`; `cp210x converter now attached to ttyUSB0` |
| SDK detected model | YDLIDAR X2 (single-channel / triangle), `Single Fixed Size: 270` points per scan, sample rate 3.00 k |
| Baud rate | 115200 |
| Scan frequency | ~6 Hz (PWM 4–8 Hz range) |
| Verified real data | Yes — ~264 points/scan, valid ranges 0.10–8 m, front obstacle measured at ~0.23 m |
| Health | "Lidar running correctly! The health status good" |

**Serial device selection:** The stable `/dev/serial/by-id/...` path is preferred and is symlinked to `/dev/ttyUSB0`. The driver resolves the by-id path first, falling back to `/dev/ttyUSB0`.

### USB webcam — Lenovo FHD Webcam

| Field | Value |
|-------|-------|
| USB vendor/product | `17ef:4831` Lenovo Lenovo FHD Webcam Audio |
| V4L2 device | `/dev/video0` (and `/dev/video1` — same UVC device, two nodes) |
| Media entity | `/dev/media3` |
| Driver | `uvcvideo` (UVC 1.00), Sonix Technology |
| Serial | `SN0001` |
| Permissions | `crw-rw----+ root video` (user `venom` is in `video` — OK) |
| dmesg identification | `Lenovo FHD Webcam Audio (17ef:4831)`, `uvcvideo 3-1:1.0: Found UVC 1.00 device` |

### Supported camera modes (from `v4l2-ctl -d /dev/video0 --list-formats-ext`)

**YUYV 4:2:2** and **MJPG (Motion-JPEG)**, both at:
- 640x480: 30, 25, 20, 15, 10, 5 fps
- 320x240: 30, 25, 20, 15, 10, 5 fps
- 640x360: 30, 20, 15, 10, 5 fps
- 800x600: 20, 15, 10, 5 fps
- 1280x720: 10, 5 fps
- 1024x768 (MJPG only): 30, 25, 20, 15, 10, 5 fps
- 1280x960 (MJPG only): 30, 25, 20, 15, 10, 5 fps
- 1920x1080: YUYV 5 fps; MJPG 30, 20, 15, 10, 5 fps

**Selected mode:** MJPG 640x480 @ 30 fps (verified actually delivers ~33 fps capture on the Pi 5).

### Other USB devices (not perception)
- `0bda:c820` Realtek 802.11ac NIC (WiFi) — `/dev/video19` etc. are unrelated Pi ISP/video nodes, not cameras.
- `3151:3020` YICHIP 2.4G Receiver (keyboard/mouse).

## Camera coverage verification

A sample frame captured at 640x480 MJPG shows a real indoor scene (office ceiling panels and fluorescent lights visible). The camera is physically aimed forward on the rover mount as installed; coverage should be verified against the rover's forward direction once the camera is mechanically positioned. No software correction is claimed for any physical misalignment.

## Warnings / connection problems

- `lsusb -nn` is **not supported** on this build (invalid option `-n`). Used plain `lsusb` instead.
- `dmesg` shows WiFi firmware load attempts (`rtw88_8821cu` register failures) — unrelated to perception, but the WiFi NIC shares the USB bus.
- The `config/lidar.yaml` previously had `simulation_mode: true` and claimed "No YDLIDAR serial device is currently connected". **This is now outdated** — the YDLIDAR X2 is connected at `/dev/ttyUSB0` and returns real data. `simulation_mode` must be set to `false` to use real hardware.

## Serial permissions

User `venom` is a member of `dialout`, `video`, `plugdev`, `gpio`, `i2c`, `spi`, `render`, `input` — sufficient for `/dev/ttyUSB0` (dialout) and `/dev/video0` (video). No `chmod 777` or `sudo` needed. No system-level changes required.

## Process conflicts

No other process was found holding `/dev/ttyUSB0` or `/dev/video0` at discovery time. If a process later holds a device, the driver's reconnect handling will report the error and retry.
