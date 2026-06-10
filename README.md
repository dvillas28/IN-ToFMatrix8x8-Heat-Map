# IN-ToFMatrix8x8-Heat-Map

Small Python viewer for the DFRobot Matrix Lidar SEN0628. It renders the sensor's 4x4 or 8x8 distance matrix as a live depth/heat map.

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Arduino bridge mode

This is the most typical setup: sensor connected to an Arduino-compatible board over I2C, board plugged into the PC over USB.

1. Install the DFRobot MatrixLidar Arduino library from `https://github.com/DFRobot/DFRobot_MatrixLidar`.
2. Upload `arduino_matrix_lidar_bridge/arduino_matrix_lidar_bridge.ino`.
3. Run the viewer:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0
```

On Windows, use a port like:

```bash
python matrix_lidar_heatmap.py --port COM3
```

If `--port` is omitted, the script tries to auto-detect a likely USB serial port.

## Raspberry Pi Pico bridge mode

If `python -m serial.tools.list_ports -v` shows something like `Pico - Board CDC`, the PC is talking to the Pico, not directly to the lidar. In that setup the Pico must run bridge code.

1. Wire the lidar to the Pico over I2C. The default bridge uses SDA `GP4`, SCL `GP5`, 3.3V, and GND.
2. Copy `pico_matrix_lidar_bridge.py` to the Pico as `main.py`.
3. Run the PC viewer with the text protocol:

```bash
python matrix_lidar_heatmap.py --protocol text --port /dev/ttyACM0
```

`--protocol text` is the default, so this is equivalent:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0
```

If Matplotlib cannot open a window and reports a non-interactive `Agg` backend, use the terminal heat map:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display terminal
```

The default `--display auto` also falls back to terminal mode when no GUI backend is available.

To check exactly what the viewer receives from the serial port:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --debug-lines 20
```

If frames arrive slowly, increase the text-frame timeout:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --frame-timeout 10
```

For the screenshot-style GUI with numbered 8x8 cells and a 0-4000 mm distance colorbar:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display gui --max-distance 4000
```

If the GUI lags behind your hand movement, keep the default stale-frame dropping and use a faster repaint interval:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display gui --max-distance 4000 --interval 20 --drain-time 0.05
```

## Direct UART mode

If the sensor is connected to the PC through a USB-to-serial adapter and speaks the DFRobot packet protocol directly:

```bash
python matrix_lidar_heatmap.py --protocol direct --port /dev/ttyUSB0
```

## Useful options

```bash
python matrix_lidar_heatmap.py --size 8 --max-distance 2000
python matrix_lidar_heatmap.py --far-is-hot
python matrix_lidar_heatmap.py --baud 115200
```

By default, closer points are brighter. Use `--far-is-hot` to invert that.

## Program arguments

Run this at any time to see the current command-line reference:

```bash
python matrix_lidar_heatmap.py --help
```

### Serial and sensor input

`--port PORT`

Serial device path or COM port. Examples: `/dev/ttyACM0`, `/dev/ttyUSB0`, `COM3`. If omitted, the program tries to auto-detect a likely USB serial device.

`--baud BAUD`

Serial baud rate. Default: `115200`. Change this only if the board firmware uses a different serial speed.

`--protocol {text,direct}`

Input protocol. Default: `text`.

Use `text` when the USB device prints rows such as `Y0: 123,456,...`. This is the mode for the Arduino/Pico bridge.

Use `direct` only when the DFRobot sensor itself is connected through a USB-to-serial adapter and accepts the DFRobot binary packet protocol directly.

`--size {4,8}`

Matrix size to read and display. Default: `8`.

### Display

`--display {auto,gui,terminal}`

Display mode. Default: `auto`.

`auto` opens the GUI when a GUI backend is available, otherwise it falls back to terminal mode.

`gui` forces the Matplotlib window.

`terminal` draws an ASCII heat map in the terminal.

`--max-distance MAX_DISTANCE`

Clamps the displayed distance scale. In GUI mode, this also sets the top of the colorbar. Example: `--max-distance 4000`.

`--far-is-hot`

Inverts the terminal heat map so farther points appear hotter/brighter. The screenshot-style GUI always shows the raw distance color scale.

### Performance and timing

`--interval INTERVAL`

Plot refresh interval in milliseconds. Default: `20`. Lower values can feel more responsive, but may use more CPU.

Example:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display gui --interval 20
```

`--drain-time DRAIN_TIME`

Seconds per GUI update spent dropping stale queued text frames. Default: `0.03`. Increasing this can reduce lag when the GUI is behind the serial stream.

Example:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display gui --drain-time 0.05
```

`--keep-stale-frames`

Disables stale-frame dropping and displays every queued text frame. This is usually worse for live hand tracking, but can be useful when debugging frame-by-frame serial output.

`--frame-timeout FRAME_TIMEOUT`

Seconds to wait for a complete text frame. Default: `5`. Increase this if the board sends rows slowly or pauses between frames.

Example:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --frame-timeout 10
```

### Debugging

`--debug-lines N`

Prints `N` raw serial lines and exits. Use this when the viewer says it cannot parse a complete frame.

Example:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --debug-lines 20
```

### Common commands

Normal GUI:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display gui --max-distance 4000
```

Lower-latency GUI:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display gui --max-distance 4000 --interval 20 --drain-time 0.05
```

Terminal mode:

```bash
python matrix_lidar_heatmap.py --port /dev/ttyACM0 --display terminal
```

Direct sensor UART mode:

```bash
python matrix_lidar_heatmap.py --protocol direct --port /dev/ttyUSB0
```
