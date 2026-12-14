"""Save a TRACA device token on a relod running a *_traca build, over USB.

Usage (PlatformIO's Python has pyserial):
    python scripts/traca_provision.py COM3
    python scripts/traca_provision.py COM3 --clear

The token is read without echo and is never printed. Start the script, then
press RESET on the board: the firmware listens for a few seconds after a cold
boot while USB is attached, and the script keeps offering the token until the
board answers.
"""
import argparse
import getpass
import re
import sys
import time

import serial

TOKEN = re.compile(r"^traca_device_[a-f0-9]{64}$")
ANSWERS = ("TRACA_TOKEN_SAVED", "TRACA_TOKEN_CLEARED", "TRACA_TOKEN_INVALID",
           "TRACA_TOKEN_SAVE_FAILED")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="serial port, e.g. COM3 or /dev/ttyACM0")
    parser.add_argument("--clear", action="store_true", help="remove the saved token")
    parser.add_argument("--timeout", type=float, default=60.0, help="seconds to keep trying")
    args = parser.parse_args()

    if args.clear:
        command = "traca-clear"
    else:
        token = getpass.getpass("TRACA device token (input hidden): ").strip()
        if not TOKEN.match(token):
            print("That is not a traca_device_ token (64 lowercase hex characters).")
            return 2
        command = f"traca-token {token}"

    print("Press RESET on the relod now (keep USB connected).")
    deadline = time.monotonic() + args.timeout
    port = None
    buffer = ""
    while time.monotonic() < deadline:
        if port is None:
            try:
                port = serial.Serial(args.port, 115200, timeout=0.2)
            except serial.SerialException:
                time.sleep(0.3)  # USB re-enumerates after reset.
                continue
        try:
            port.write((command + "\n").encode("ascii"))
            buffer += port.read(512).decode("utf-8", "replace")
        except serial.SerialException:
            port.close()
            port = None
            continue
        for answer in ANSWERS:
            if answer in buffer:
                print(answer)
                port.close()
                return 0 if answer in ("TRACA_TOKEN_SAVED", "TRACA_TOKEN_CLEARED") else 1
        buffer = buffer[-256:]
        time.sleep(0.3)
    print("No answer from the board. Is it running a *_traca build, and did you press RESET?")
    return 1


if __name__ == "__main__":
    sys.exit(main())
