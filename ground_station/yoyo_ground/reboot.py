"""Reboot one attached board into its bootloader"""

import argparse
import sys

from .device import devices, flashing

EXIT_REBOOTING = 0
EXIT_ROLE_MISMATCH = 3  # Nothing was sent, so --override goes ahead
EXIT_UNAVAILABLE = 4  # The reason is printed


def main() -> int:
    parser = argparse.ArgumentParser(prog="python -m yoyo_ground.reboot")
    parser.add_argument("--role", choices=flashing.ROLES, required=True, help="Flash board as a flight or ground unit")  # flight / ground
    parser.add_argument("--override", action="store_true", help="Ignore role check")
    parser.add_argument("--port", help="Serial port of the board to reboot (optional if only one board is present)")
    args = parser.parse_args()

    if args.port is not None:
        port = args.port
    else:
        consoles = devices.list_consoles()
        if len(consoles) != 1:
            print(f"{len(consoles)} boards are running on USB. Specify --port to pick one.")
            return EXIT_UNAVAILABLE
        port = consoles[0].port

    board_role = devices.probe_role(port)
    if board_role is None:
        print(f"The board on {port} is not answering. It may be busy or on old firmware.")
        return EXIT_UNAVAILABLE
    if board_role != args.role and not args.override:
        print(f"The board on {port} is a {board_role} board.")
        return EXIT_ROLE_MISMATCH

    try:
        flashing.request_dfu(port, board_role)
    except (flashing.FlashError, OSError) as exc:
        print(f"Could not reboot the board on {port}: {exc}")
        return EXIT_UNAVAILABLE
    print(f"The {board_role} board on {port} is rebooting into flashing mode.")
    return EXIT_REBOOTING


if __name__ == "__main__":
    sys.exit(main())
