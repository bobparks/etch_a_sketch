#!/usr/bin/env python3
"""Send drawings to a motorized Etch A Sketch running GRBL 1.1 on an Arduino Uno.

One-time setup on the Mac, from the folder holding this file:
    python3 -m venv venv
    venv/bin/pip install pyserial

Commands (run each as: venv/bin/python etch.py COMMAND):
    ports              list serial ports
    check [FILE]       have GRBL check a drawing without moving (bare Uno is fine)
    square [SIZE]      draw a test square, 40 mm by default
    calibrate x|y      draw a pattern for measuring scale and slack on one knob
    send FILE          draw a G-code file
    jog DX DY          move the stylus by DX, DY mm
    cmd TEXT           send one raw GRBL line, e.g.  cmd '$$'  or  cmd '$100=80'

Add --dry-run to square, calibrate or send to print the G-code without a board.
Press Ctrl-C to stop the motors.

Every drawing starts at the stylus's current position, which becomes 0,0 (the
bottom-left of the drawing). X goes right, Y goes up.
"""

import argparse
import re
import sys
import time

# ---- Settings to edit for your machine --------------------------------------
SLACK_X = 0.0     # mm of slack when the left knob reverses (see: calibrate x)
SLACK_Y = 0.0     # mm of slack when the right knob reverses (see: calibrate y)
WIDTH = 140.0     # mm the drawing may extend right of the start point
HEIGHT = 90.0     # mm the drawing may extend above the start point
FEED = 300.0      # drawing speed, mm per minute
# ------------------------------------------------------------------------------

BAUD = 115200
CAL_LENGTH = 40.0
USB_VENDORS = {0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4}  # Arduino and clone chips


class EtchError(Exception):
    """A problem to show the user without a traceback."""


# ---- Turning a drawing into G-code -------------------------------------------

def square_path(size):
    return [(size, 0), (size, size), (0, size), (0, 0)]


def calibration_path(axis):
    """A wide, flat Z shape with a short tick at each end.

    The first 10 mm takes up any slack, so the long stroke after it has its true
    length. Both ticks are drawn at the same coordinate, so the sideways gap
    between them is the slack.
    """
    far = 10 + CAL_LENGTH
    path = [(10, 0), (10, 10), (far, 10), (far, 13), (10, 13), (10, 23)]
    return path if axis == "x" else [(y, x) for x, y in path]


def read_gcode(text, feed):
    """Read simple G-code into a list of (x, y, feed) points.

    Anything this machine can't do is an error, so a bad file is rejected before
    the motors move.
    """
    ignored = {("G", 17), ("G", 21), ("G", 90), ("G", 94)}
    points = []
    x = y = 0.0
    moving = False
    for number, raw in enumerate(text.splitlines(), 1):
        line = re.sub(r"\(.*?\)|;.*", "", raw).upper()
        line = re.sub(r"\s+", "", line)
        if line in ("", "%"):
            continue

        def fail(why):
            raise EtchError(f"Line {number} ({raw.strip()}): {why}")

        words = re.findall(r"([A-Z])([-+]?(?:\d+\.?\d*|\.\d+))", line)
        if "".join(a + b for a, b in words) != line:
            fail("can't read this as G-code.")
        words = [(letter, float(value)) for letter, value in words]
        axes = {}
        set_zero = finished = False
        for letter, value in words:
            if letter in "XY":
                axes[letter] = value
            elif letter == "F":
                if value <= 0:
                    fail("the speed must be above 0.")
                feed = value
            elif letter == "N" or (letter, value) in ignored:
                pass
            elif letter == "G" and value in (0, 1):
                moving = True  # The stylus can't lift, so G0 draws just like G1.
            elif letter == "G" and value == 92:
                set_zero = True
            elif letter == "M" and value in (2, 30):
                finished = True
            elif letter == "G" and value in (2, 3):
                fail("arcs aren't supported. Use short G1 lines instead.")
            elif letter == "Z":
                fail("the stylus can't lift, so Z moves aren't possible.")
            else:
                fail(f"{letter}{value:g} isn't supported.")
        if set_zero:
            if points or axes != {"X": 0, "Y": 0}:
                fail("only 'G92 X0 Y0' before the first move is supported.")
        elif axes:
            if not moving:
                fail("needs a G1 before the first coordinates.")
            x, y = axes.get("X", x), axes.get("Y", y)
            points.append((x, y, feed))
        if finished:
            break
    if not points:
        raise EtchError("That file has no moves in it.")
    return points


def check_bounds(points, width, height):
    for x, y, _ in points:
        if not (0 <= x <= width and 0 <= y <= height):
            raise EtchError(
                f"The drawing goes to X{x:g} Y{y:g}, outside the allowed area of "
                f"{width:g} x {height:g} mm. Shrink it, or change --width/--height."
            )


def build_program(points, slack_x, slack_y, feed):
    """Return GRBL lines for the points, adding extra travel at each reversal."""
    slack = (slack_x, slack_y)
    program = ["G21 G90 G94", "G92 X0 Y0"]
    if any(slack):
        # Push both axes left/down until the slack is certainly used up, then call
        # that spot 0,0. From here on we know which side the slack is on.
        seat = [-(s + 0.5) if s else 0 for s in slack]
        program += [f"G1 X{seat[0]:.3f} Y{seat[1]:.3f} F{feed:g}", "G92 X0 Y0"]

    here = [0.0, 0.0]        # where the stylus is
    offset = [0.0, 0.0]      # how far each motor is ahead of the stylus
    for x, y, speed in points:
        target = [round(x, 3), round(y, 3)]
        if target == here:
            continue
        new_offset = list(offset)
        for i in (0, 1):
            if target[i] != here[i]:
                new_offset[i] = slack[i] if target[i] > here[i] else 0.0
        if new_offset != offset:
            # Turns the knob through its slack. The stylus stays still.
            program.append(_move(here, new_offset, speed))
            offset = new_offset
        program.append(_move(target, offset, speed))
        here = target
    return program


def _move(position, offset, feed):
    return f"G1 X{position[0] + offset[0]:.3f} Y{position[1] + offset[1]:.3f} F{feed:g}"


# ---- Talking to GRBL -----------------------------------------------------------

def import_serial():
    try:
        import serial
        import serial.tools.list_ports
    except ImportError:
        raise EtchError(
            "pyserial isn't installed. In this folder, run:\n"
            "  python3 -m venv venv\n"
            "  venv/bin/pip install pyserial\n"
            "then start this script with venv/bin/python."
        )
    return serial


def find_port():
    ports = import_serial().tools.list_ports.comports()
    likely = [p.device for p in ports if p.vid in USB_VENDORS]
    if len(likely) == 1:
        return likely[0]
    if likely:
        raise EtchError("Found several boards. Pick one with --port:\n  " + "\n  ".join(likely))
    raise EtchError("No Arduino found. Plug it in, or run 'ports' and pass one with --port.")


class Grbl:
    def __init__(self, port):
        self.serial_module = import_serial()
        try:
            self.serial = self.serial_module.Serial(port, BAUD, timeout=0.25, write_timeout=5)
        except self.serial_module.SerialException as error:
            raise EtchError(
                f"Couldn't open {port}: {error}\n"
                "If the Arduino Serial Monitor is open, close it and try again."
            )
        try:
            self._wait_for_greeting(port)
        except BaseException:
            self.serial.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.serial.close()

    def _read(self):
        """Return the next line, or '' if nothing arrives within 0.25 s."""
        return self.serial.readline().decode("ascii", "replace").strip()

    def _wait_for_greeting(self, port):
        # Opening the port normally restarts an Uno. If it didn't, ask for a restart.
        for wait in (4, 3):
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                line = self._read()
                if line.startswith("Grbl "):
                    print(f"Connected to {line.split('[')[0].strip()} on {port}")
                    # With homing on, GRBL starts locked. We have no limit switches
                    # and set our own 0,0, so unlocking is safe.
                    self.send("$X")
                    return
            self.serial.write(b"\x18")
        raise EtchError(
            f"{port} opened, but GRBL didn't answer. Check that the grblUpload "
            "sketch is on the Uno and that this is the right port."
        )

    def send(self, line, show=False):
        """Send one line and wait for GRBL's 'ok'."""
        self.serial.write((line + "\n").encode("ascii"))
        last_heard = asked = time.monotonic()
        while True:
            reply = self._read()
            now = time.monotonic()
            if reply:
                last_heard = now
            elif now - last_heard > 6:
                raise EtchError("GRBL stopped answering. Check the USB cable.")
            elif now - asked > 1:
                self.serial.write(b"?")  # A long move is normal, so check it's alive.
                asked = now
            if reply == "ok":
                return
            if reply.startswith("error:"):
                raise EtchError(f"GRBL rejected '{line}' with {reply}.")
            if reply.startswith("ALARM:") or reply.startswith("<Alarm"):
                raise EtchError(f"GRBL stopped with {reply}.")
            if reply.startswith("Grbl "):
                raise EtchError("The Arduino restarted partway through. Check its power.")
            if show and reply and not reply.startswith("<"):
                print(reply)

    def run(self, program):
        for number, line in enumerate(program, 1):
            self.send(line)
            print(f"\rSent {number} of {len(program)} lines", end="", flush=True)
        print("\nWaiting for the last moves to finish...")
        self.send("G4 P0.01")  # GRBL answers this only once all motion is done.

    def stop(self):
        """Slow to a halt, then clear everything still queued."""
        self.serial.write(b"!")
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            self.serial.write(b"?")
            if self._read().startswith(("<Hold:0", "<Idle", "<Alarm", "<Check")):
                break
        self.serial.write(b"\x18")
        self.serial.flush()


# ---- Command line ----------------------------------------------------------------

def positive(text):
    value = float(text)
    if not 0 < value < 10000:
        raise argparse.ArgumentTypeError("must be above 0")
    return value


def slack_mm(text):
    value = float(text)
    if not 0 <= value <= 10:
        raise argparse.ArgumentTypeError("must be between 0 and 10 mm")
    return value


def parse_args():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")

    board = argparse.ArgumentParser(add_help=False)
    board.add_argument("--port", help="serial port (found automatically if left out)")
    speed = argparse.ArgumentParser(add_help=False)
    speed.add_argument("--feed", type=positive, default=FEED, help="mm per minute")
    drawing = argparse.ArgumentParser(add_help=False)
    drawing.add_argument("--slack-x", type=slack_mm, default=SLACK_X, help="mm")
    drawing.add_argument("--slack-y", type=slack_mm, default=SLACK_Y, help="mm")
    drawing.add_argument("--width", type=positive, default=WIDTH, help="mm")
    drawing.add_argument("--height", type=positive, default=HEIGHT, help="mm")
    dry = argparse.ArgumentParser(add_help=False)
    dry.add_argument("--dry-run", action="store_true", help="print the G-code only")

    commands.add_parser("ports")
    check = commands.add_parser("check", parents=[board, speed, drawing])
    check.add_argument("file", nargs="?")
    square = commands.add_parser("square", parents=[board, speed, drawing, dry])
    square.add_argument("size", nargs="?", type=positive, default=40.0)
    calibrate = commands.add_parser("calibrate", parents=[board, speed, drawing, dry])
    calibrate.add_argument("axis", choices=["x", "y"])
    send = commands.add_parser("send", parents=[board, speed, drawing, dry])
    send.add_argument("file")
    jog = commands.add_parser("jog", parents=[board, speed])
    jog.add_argument("dx", type=float)
    jog.add_argument("dy", type=float)
    cmd = commands.add_parser("cmd", parents=[board])
    cmd.add_argument("text")
    return parser.parse_args()


def make_program(args):
    if getattr(args, "file", None):
        try:
            with open(args.file, encoding="utf-8") as handle:
                points = read_gcode(handle.read(), args.feed)
        except (OSError, UnicodeDecodeError) as error:
            raise EtchError(f"Couldn't read {args.file}: {error}")
    else:
        if args.command == "calibrate":
            path = calibration_path(args.axis)
        else:
            path = square_path(getattr(args, "size", 40.0))
        points = [(x, y, args.feed) for x, y in path]
    check_bounds(points, args.width, args.height)
    return build_program(points, args.slack_x, args.slack_y, args.feed)


def print_calibration_help(axis, slack):
    if axis == "x":
        setting, first, second, beyond = "$100", "lower", "upper", "to the right of"
    else:
        setting, first, second, beyond = "$101", "left", "right", "above"
    print(f"""
1. Scale: the {first} long stroke should be {CAL_LENGTH:g} mm, from the first tick to the corner.
   If not, new {setting} = current {setting} x {CAL_LENGTH:g} / measured length.
   See the current value with  cmd '$$'  and set it with  cmd '{setting}=VALUE'.
   Then draw this pattern again before doing step 2.
2. Slack: the {first} and {second} ticks should line up. Measure the offset between them.
   If the {second} tick is {beyond} the {first} one, add the offset to SLACK_{axis.upper()}
   (now {slack:g}) at the top of this script. If it's the other way, subtract it.""")


def main():
    args = parse_args()
    if args.command == "ports":
        ports = import_serial().tools.list_ports.comports()
        for port in ports:
            print(f"{port.device}  {port.description}")
        if not ports:
            print("No serial ports found.")
        return

    if args.command == "jog":
        program = ["G21 G91 G94", f"G1 X{args.dx:.3f} Y{args.dy:.3f} F{args.feed:g}", "G90"]
    elif args.command != "cmd":
        program = make_program(args)
        if getattr(args, "dry_run", False):
            print("\n".join(program))
            return

    with Grbl(args.port or find_port()) as grbl:
        try:
            if args.command == "cmd":
                grbl.send(args.text, show=True)
                return
            if args.command == "check":
                grbl.send("$C")
                grbl.run(program)
                grbl.send("$C")
                print("GRBL accepted every line. Nothing moved.")
                return
            grbl.run(program)
        except (KeyboardInterrupt, EtchError):
            grbl.stop()
            raise
    print("Done.")
    if args.command == "calibrate":
        print_calibration_help(args.axis, getattr(args, f"slack_{args.axis}"))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\nStopped. Move the stylus back to your start point before drawing again.")
    except EtchError as error:
        sys.exit(f"\n{error}")
    except OSError as error:  # Includes pyserial's errors, such as an unplugged cable.
        sys.exit(f"\nLost the connection to the Arduino: {error}")
