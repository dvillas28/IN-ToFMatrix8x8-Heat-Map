#!/usr/bin/env python3
"""
Live heat-map viewer for the DFRobot Matrix Lidar SEN0628.

Supported input modes:
  text   - reads DFRobot Arduino example rows: "Y0: 123,456,..."
  direct - talks to the sensor over its UART packet protocol
"""

from __future__ import annotations

import argparse
import os
import re
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterable

try:
    import numpy as np
    from serial import Serial, SerialException
    from serial.tools import list_ports
except ModuleNotFoundError as exc:
    DEPENDENCY_ERROR = exc
else:
    DEPENDENCY_ERROR = None

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

try:
    import matplotlib
except ModuleNotFoundError as exc:
    MATPLOTLIB_ERROR = exc
else:
    MATPLOTLIB_ERROR = None


ROW_RE = re.compile(r"^\s*Y\s*(?P<row>\d+)\s*[:=]\s*(?P<values>.*)$", re.IGNORECASE)
VALUE_RE = re.compile(r"-?\d+")

STATUS_SUCCESS = 0x53
STATUS_FAILED = 0x63
CMD_SET_MODE = 0x01
CMD_ALL_DATA = 0x02


@dataclass
class Frame:
    values: np.ndarray
    timestamp: float


@dataclass
class GuiState:
    last_timestamp: float | None = None
    fps: float = 0.0
    dropped_frames: int = 0


def find_serial_port(preferred: str | None) -> str:
    if preferred:
        return preferred

    ports = list(list_ports.comports())
    if not ports:
        raise RuntimeError("No serial ports found. Pass one with --port, for example /dev/ttyACM0 or COM3.")

    scored = []
    for port in ports:
        text = " ".join(str(part).lower() for part in (port.device, port.description, port.manufacturer, port.hwid))
        score = 0
        for token in ("arduino", "wch", "ch340", "cp210", "usb serial", "ttyacm", "ttyusb"):
            if token in text:
                score += 1
        scored.append((score, port.device, port.description))

    scored.sort(reverse=True)
    return scored[0][1]


def open_serial(port: str, baud: int, timeout: float) -> Serial:
    try:
        ser = Serial(port, baudrate=baud, timeout=timeout)
    except SerialException as exc:
        raise RuntimeError(f"Could not open {port}: {exc}") from exc

    # Arduino-style boards reset when the serial port opens. Give them a breath.
    time.sleep(2.0)
    ser.reset_input_buffer()
    return ser


def parse_row_values(text: str, width: int) -> list[int] | None:
    values = [int(match.group(0)) for match in VALUE_RE.finditer(text)]
    if len(values) < width:
        return None
    return values[:width]


def read_text_frame(ser: Serial, size: int, timeout: float = 5.0) -> Frame:
    rows: dict[int, list[int]] = {}
    last_lines: list[str] = []
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue

        line = raw.decode("utf-8", errors="replace").strip()
        last_lines.append(line)
        last_lines = last_lines[-5:]

        match = ROW_RE.match(line)
        if not match:
            continue

        row = int(match.group("row"))
        values = parse_row_values(match.group("values"), size)
        if values is None or not 0 <= row < size:
            continue

        rows[row] = values
        if len(rows) == size and all(index in rows for index in range(size)):
            matrix = np.array([rows[index] for index in range(size)], dtype=np.float32)
            return Frame(matrix, time.time())

    rows_seen = ",".join(str(index) for index in sorted(rows)) or "none"
    sample = " | ".join(last_lines) if last_lines else "no serial lines read"
    raise TimeoutError(f"No complete text frame received; rows seen: {rows_seen}; recent lines: {sample}")


def send_packet(ser: Serial, cmd: int, args: Iterable[int] = ()) -> None:
    payload = bytes(args)
    arg_count = len(payload) + 1
    packet = bytes([0x55, (arg_count >> 8) & 0xFF, arg_count & 0xFF, cmd]) + payload
    ser.write(packet)
    ser.flush()


def recv_packet(ser: Serial, expected_cmd: int, timeout: float = 8.0) -> bytes:
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        status = ser.read(1)
        if not status:
            continue

        status_byte = status[0]
        if status_byte not in (STATUS_SUCCESS, STATUS_FAILED):
            continue

        header_tail = ser.read(3)
        if len(header_tail) != 3:
            continue

        cmd, len_l, len_h = header_tail
        length = (len_h << 8) | len_l
        payload = ser.read(length)
        if len(payload) != length or cmd != expected_cmd:
            continue

        if status_byte == STATUS_FAILED:
            code = payload[0] if payload else "unknown"
            raise RuntimeError(f"Sensor rejected command {expected_cmd} with error {code}")

        return payload

    raise TimeoutError(f"Timed out waiting for response to command {expected_cmd}")


def configure_direct_sensor(ser: Serial, size: int) -> None:
    send_packet(ser, CMD_SET_MODE, [0, 0, 0, size])
    recv_packet(ser, CMD_SET_MODE)
    time.sleep(5.0)


def read_direct_frame(ser: Serial, size: int) -> Frame:
    send_packet(ser, CMD_ALL_DATA)
    payload = recv_packet(ser, CMD_ALL_DATA, timeout=1.0)
    expected_bytes = size * size * 2
    if len(payload) < expected_bytes:
        raise RuntimeError(f"Sensor returned {len(payload)} bytes, expected at least {expected_bytes}")

    values = struct.unpack("<" + "H" * (size * size), payload[:expected_bytes])
    matrix = np.array(values, dtype=np.float32).reshape((size, size))
    return Frame(matrix, time.time())


def frame_to_display(values: np.ndarray, near_is_hot: bool, max_distance: float | None) -> np.ndarray:
    matrix = values.copy()
    matrix[matrix <= 0] = np.nan

    if max_distance is not None:
        matrix = np.clip(matrix, 0, max_distance)

    if near_is_hot:
        finite = matrix[np.isfinite(matrix)]
        if finite.size:
            ceiling = max_distance if max_distance is not None else float(np.nanmax(finite))
            matrix = ceiling - matrix

    return matrix


def is_interactive_matplotlib_backend() -> bool:
    if MATPLOTLIB_ERROR is not None:
        return False

    backend = matplotlib.get_backend().lower()
    non_interactive = ("agg", "pdf", "ps", "svg", "template", "cairo")
    return not any(name in backend for name in non_interactive)


def normalize_for_heat(values: np.ndarray, near_is_hot: bool, max_distance: float | None) -> np.ndarray:
    display = frame_to_display(values, near_is_hot=near_is_hot, max_distance=max_distance)
    finite = display[np.isfinite(display)]
    normalized = np.zeros(display.shape, dtype=np.float32)

    if not finite.size:
        return normalized

    low = float(np.nanmin(finite))
    high = float(np.nanmax(finite))
    if low == high:
        normalized[np.isfinite(display)] = 1.0
        return normalized

    normalized = (display - low) / (high - low)
    normalized[~np.isfinite(normalized)] = 0.0
    return np.clip(normalized, 0.0, 1.0)


def terminal_cell(value: float) -> str:
    ramp = ("  ", "..", "::", "##", "@@")
    colors = (34, 36, 32, 33, 31)
    index = min(len(ramp) - 1, max(0, int(round(value * (len(ramp) - 1)))))
    return f"\033[{colors[index]}m{ramp[index]}\033[0m"


def print_terminal_frame(frame: Frame, near_is_hot: bool, max_distance: float | None) -> None:
    normalized = normalize_for_heat(frame.values, near_is_hot=near_is_hot, max_distance=max_distance)
    raw_finite = frame.values[np.isfinite(frame.values) & (frame.values > 0)]

    sys.stdout.write("\033[2J\033[H")
    print("DFRobot Matrix Lidar Depth Map")
    print("Closer is hotter/brighter" if near_is_hot else "Farther is hotter/brighter")

    if raw_finite.size:
        print(f"nearest: {float(np.nanmin(raw_finite)):.0f}   farthest: {float(np.nanmax(raw_finite)):.0f}")
    else:
        print("no valid points")

    print()
    for row in normalized:
        print(" ".join(terminal_cell(float(value)) for value in row))

    print("\nCtrl+C to quit")
    sys.stdout.flush()


def run_terminal_viewer(ser: Serial, reader, args: argparse.Namespace) -> int:
    try:
        while True:
            try:
                frame = reader(ser, args.size)
            except TimeoutError as exc:
                sys.stdout.write("\033[2J\033[H")
                print(f"Waiting for lidar frames: {exc}")
                print("Ctrl+C to quit")
                sys.stdout.flush()
                continue
            except Exception as exc:  # noqa: BLE001 - hardware can be temporarily noisy.
                sys.stdout.write("\033[2J\033[H")
                print(f"Read error: {exc}")
                print("Ctrl+C to quit")
                sys.stdout.flush()
                time.sleep(0.25)
                continue

            print_terminal_frame(frame, near_is_hot=not args.far_is_hot, max_distance=args.max_distance)
            time.sleep(max(args.interval, 1) / 1000.0)
    except KeyboardInterrupt:
        print()
        return 0


def print_debug_lines(ser: Serial, count: int) -> int:
    print(f"Reading {count} raw serial lines:")
    for _ in range(count):
        raw = ser.readline()
        if raw:
            print(raw.decode("utf-8", errors="replace").rstrip())
        else:
            print("<timeout waiting for line>")
    return 0


def read_latest_available_frame(ser: Serial, reader, args: argparse.Namespace) -> Frame:
    frame = reader(ser, args.size)

    if args.protocol != "text" or args.keep_stale_frames:
        return frame

    deadline = time.monotonic() + args.drain_time
    while getattr(ser, "in_waiting", 0) > 0 and time.monotonic() < deadline:
        try:
            frame = read_text_frame(ser, args.size, timeout=0.02)
        except TimeoutError:
            break
        except Exception:
            break

    return frame


def run_gui_viewer(ser: Serial, reader, args: argparse.Namespace) -> int:
    if MATPLOTLIB_ERROR is not None:
        print(f"Missing Python package: {MATPLOTLIB_ERROR.name}", file=sys.stderr)
        print("Install GUI dependencies with: pip install matplotlib", file=sys.stderr)
        return 2

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    initial = np.zeros((args.size, args.size), dtype=np.float32)
    vmax = args.max_distance if args.max_distance is not None else 4000.0
    state = GuiState()

    fig, ax = plt.subplots(figsize=(8, 6), facecolor="#17182b")
    if fig.canvas.manager is not None:
        fig.canvas.manager.set_window_title("DFRobot Matrix Lidar Heat Map")
    fig.subplots_adjust(left=0.08, right=0.86, top=0.9, bottom=0.12)

    image = ax.imshow(initial, interpolation="nearest", cmap="plasma_r", origin="upper", vmin=0, vmax=vmax)
    colorbar = fig.colorbar(image, ax=ax, fraction=0.046, pad=0.04)
    colorbar.set_label("Distance (mm)", color="#e8e8f2", fontweight="bold")
    colorbar.ax.tick_params(colors="#e8e8f2")
    colorbar.outline.set_edgecolor("#34364f")

    ax.set_title("DFRobot Matrix LiDAR - 8x8 Depth Map", color="#f2f2f7", fontsize=14, pad=12)
    ax.set_facecolor("#17182b")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_xticks(range(args.size))
    ax.set_yticks(range(args.size))
    ax.tick_params(colors="#d8d8e6", labelsize=11)
    ax.xaxis.label.set_color("#d8d8e6")
    ax.yaxis.label.set_color("#d8d8e6")
    for spine in ax.spines.values():
        spine.set_color("#34364f")

    labels = []
    for y in range(args.size):
        row_labels = []
        for x in range(args.size):
            label = ax.text(
                x,
                y,
                "",
                ha="center",
                va="center",
                fontsize=8,
                fontweight="bold",
                color="#111111",
            )
            row_labels.append(label)
        labels.append(row_labels)

    fps_text = fig.text(
        0.015,
        0.025,
        "",
        ha="left",
        va="bottom",
        color="#cfd0dd",
        fontsize=9,
    )

    def update(_frame_index: int):
        try:
            frame = read_latest_available_frame(ser, reader, args)
        except Exception as exc:  # noqa: BLE001 - keep UI alive while the device settles.
            ax.set_title(f"Read error: {exc}")
            return [image, fps_text, *[label for row in labels for label in row]]

        if state.last_timestamp is not None:
            elapsed = max(frame.timestamp - state.last_timestamp, 1e-6)
            instant_fps = 1.0 / elapsed
            state.fps = instant_fps if state.fps == 0.0 else (state.fps * 0.85) + (instant_fps * 0.15)
        state.last_timestamp = frame.timestamp

        display = frame.values.copy()
        display[display <= 0] = np.nan
        display = np.clip(display, 0, vmax)
        image.set_data(display)

        for y in range(args.size):
            for x in range(args.size):
                value = frame.values[y, x]
                label = labels[y][x]
                if np.isfinite(value) and value > 0:
                    label.set_text(f"{value:.0f}")
                    label.set_color("#f4f4f8" if value >= vmax * 0.35 else "#111111")
                else:
                    label.set_text("")

        ax.set_title(f"DFRobot Matrix LiDAR - {args.size}x{args.size} Depth Map", color="#f2f2f7", fontsize=14, pad=12)
        fps_text.set_text(f"{state.fps:.1f} fps" if state.fps else "")
        return [image, fps_text, *[label for row in labels for label in row]]

    animation = FuncAnimation(fig, update, interval=args.interval, blit=False, cache_frame_data=False)
    plt.show()
    # Keep a reference until after the UI exits; Matplotlib otherwise may stop it early.
    _ = animation
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Live depth/heat-map viewer for DFRobot Matrix Lidar.")
    parser.add_argument("--port", help="Serial port, e.g. /dev/ttyACM0, /dev/ttyUSB0, COM3. Auto-detected if omitted.")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate. Default: 115200.")
    parser.add_argument("--size", type=int, choices=(4, 8), default=8, help="Matrix size. Default: 8.")
    parser.add_argument(
        "--protocol",
        choices=("text", "direct"),
        default="text",
        help="text reads Arduino bridge rows; direct talks to the sensor UART protocol. Default: text.",
    )
    parser.add_argument("--max-distance", type=float, help="Clamp display to this distance, in the sensor's units.")
    parser.add_argument("--far-is-hot", action="store_true", help="Make farther objects brighter instead of closer objects.")
    parser.add_argument("--interval", type=int, default=20, help="Plot refresh interval in milliseconds. Default: 20.")
    parser.add_argument(
        "--drain-time",
        type=float,
        default=0.03,
        help="Seconds per GUI update spent dropping stale queued text frames. Default: 0.03.",
    )
    parser.add_argument(
        "--keep-stale-frames",
        action="store_true",
        help="Display every queued text frame instead of dropping old frames to reduce latency.",
    )
    parser.add_argument(
        "--frame-timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for a complete text frame. Default: 5.",
    )
    parser.add_argument(
        "--debug-lines",
        type=int,
        metavar="N",
        help="Print N raw serial lines and exit. Useful for checking the text format.",
    )
    parser.add_argument(
        "--display",
        choices=("auto", "gui", "terminal"),
        default="auto",
        help="Display mode. auto uses GUI when available, otherwise terminal. Default: auto.",
    )
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()

    if DEPENDENCY_ERROR is not None:
        print(f"Missing Python package: {DEPENDENCY_ERROR.name}", file=sys.stderr)
        print("Install dependencies with: pip install -r requirements.txt", file=sys.stderr)
        return 2

    try:
        port = find_serial_port(args.port)
        ser = open_serial(port, args.baud, timeout=0.2)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    print(f"Reading {args.size}x{args.size} frames from {port} at {args.baud} baud using {args.protocol} protocol.")

    if args.debug_lines:
        try:
            return print_debug_lines(ser, args.debug_lines)
        finally:
            ser.close()

    if args.protocol == "direct":
        try:
            configure_direct_sensor(ser, args.size)
        except Exception as exc:  # noqa: BLE001 - show hardware/protocol failures cleanly.
            print(f"Could not configure the sensor: {exc}", file=sys.stderr)
            return 3

    if args.protocol == "text":
        reader = lambda serial_port, size: read_text_frame(serial_port, size, timeout=args.frame_timeout)
    else:
        reader = read_direct_frame

    try:
        if args.display == "terminal":
            return run_terminal_viewer(ser, reader, args)

        if args.display == "auto" and not is_interactive_matplotlib_backend():
            print("Matplotlib has no interactive window backend; using terminal display.")
            return run_terminal_viewer(ser, reader, args)

        return run_gui_viewer(ser, reader, args)
    finally:
        ser.close()


if __name__ == "__main__":
    raise SystemExit(main())
