# Magnetic Disk Alignment Jig Firmware

ESP32-S3 firmware that spins a motor for a configurable duration and speed to align magnetic disks. Controlled via GPIO buttons and a WiFi-hosted web UI.

## Hardware

- Controller: ESP32-S3
- Motor communication: RS485 (TXD = GPIO 4, RXD = GPIO 5)
- Start button: GPIO 36 (active low, internal pull-up) — triggers the spin sequence
- Reset button: GPIO 35 (active low, internal pull-up) — sends system reset to motor

Wire each button to short the GPIO to ground when pressed.

The motor is addressed using alias 255 (broadcast), so it works regardless of the alias configured in the motor.

## WiFi

The ESP32 creates a WiFi access point:

- SSID: `Magnetic_Disk_Alignment_Jig`
- Password: `Magnetic_Disk_Alignment_Jig`

Connect to this network and navigate to `192.168.4.1` to access the web UI.

## Spin Sequence

When triggered (via GPIO button or web UI), the following sequence runs:

1. System reset (broadcast)
2. Wait 1 second
3. Set motor current (configurable, default 100)
4. Set maximum position deviation to 2,000,000,000
5. Enable MOSFETs
6. Rotate at configured speed for configured duration (default: 1 rotation/sec for 10 seconds)
7. Disable MOSFETs

## Configurable Settings

All settings are adjustable through the web interface and persist across reboots:

| Setting | Default | Range |
|---------|---------|-------|
| Motor Current | 100 | 0–390 |
| Spin Duration | 10.0 s | > 0 |
| Spin Speed | 1.0 rps | > 0 |

## Build / Upload

- Build: `pio run`
- Upload: `pio run -t upload`
- Test: `./test.sh`
