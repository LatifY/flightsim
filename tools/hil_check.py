import argparse
import re
import socket
import subprocess
import sys
import time

from udp_client import decode_state, encode_autopilot, free_udp_port

HOLD = 2
TARGET_ALTITUDE = 120.0
TRIM_THROTTLE = 0.774


def fly(sock, input_port, seconds):
    deadline = time.monotonic() + seconds
    next_command = 0.0
    sequence = 0
    last = None
    while time.monotonic() < deadline:
        if time.monotonic() >= next_command:
            sock.sendto(encode_autopilot(sequence, HOLD, TARGET_ALTITUDE, 0.0, 25.0), ("127.0.0.1", input_port))
            sequence += 1
            next_command = time.monotonic() + 0.1
        try:
            decoded = decode_state(sock.recvfrom(1024)[0])
        except socket.timeout:
            continue
        if decoded is not None:
            last = decoded[2]
    return last


def field(pattern, text):
    match = re.search(pattern, text)
    return int(match.group(1)) if match else None


def check(connected, unplugged, summary):
    failures = []
    if connected is None or abs(-connected[2] - TARGET_ALTITUDE) > 3.0:
        failures.append("the board did not climb to the target altitude")
    if unplugged is None or abs(unplugged[19] - TRIM_THROTTLE) > 0.002:
        failures.append("the server did not fall back to trim after the board disappeared")
    sent = field(r"(\d+) sensor frames", summary)
    received = field(r"(\d+) commands, \d+ gains", summary)
    if not sent or received is None or received < 0.98 * sent:
        failures.append(f"{received} commands for {sent} sensor frames")
    if field(r"board err (\d+)", summary) != 0:
        failures.append("damaged frames on a pseudo-terminal")
    return failures


def main():
    parser = argparse.ArgumentParser(description="Fly the server with the virtual board on a pseudo-terminal.")
    parser.add_argument("--server", required=True)
    parser.add_argument("--board", required=True)
    parser.add_argument("--seconds", type=float, default=9.0)
    args = parser.parse_args()

    board = subprocess.Popen([args.board], stdout=subprocess.PIPE, text=True)
    server = None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            device = board.stdout.readline().strip()
            sock.bind(("127.0.0.1", 0))
            sock.settimeout(0.05)
            input_port = free_udp_port()
            command = [args.server, "--hil", device, "--state-port", str(sock.getsockname()[1]), "--input-port", str(input_port)]
            server = subprocess.Popen(command, stdout=subprocess.PIPE, text=True)
            connected = fly(sock, input_port, args.seconds)
            board.terminate()
            board.wait(timeout=5)
            unplugged = fly(sock, input_port, 1.0)
            server.terminate()
            summary = server.communicate(timeout=5)[0]
        finally:
            for process in (board, server):
                if process is not None and process.poll() is None:
                    process.kill()
    print(summary, end="")
    failures = check(connected, unplugged, summary)
    for failure in failures:
        print(f"FAIL: {failure}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
