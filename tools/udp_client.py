import argparse
import socket
import struct
import subprocess
import sys
import time

MAGIC = 0x4653
VERSION = 2
TYPE_STATE = 1
TYPE_INPUT = 2
TYPE_AUTOPILOT = 3
HEADER = struct.Struct("<HBBId")
STATE = struct.Struct("<20fB3x3f")
INPUT = struct.Struct("<4f")
AUTOPILOT = struct.Struct("<B3x3f")
STATE_SIZE = HEADER.size + STATE.size
MARKER_ALTITUDE = 123.0


class Stats:
    def __init__(self):
        self.received = 0
        self.rejected = 0
        self.first_seq = None
        self.last_seq = None
        self.reordered = 0
        self.last_state = None
        self.arrivals = []

    def add(self, seq, sim_time, values, arrival):
        if self.first_seq is None:
            self.first_seq = seq
        if self.last_seq is not None and seq <= self.last_seq:
            self.reordered += 1
        else:
            self.last_seq = seq
        self.received += 1
        self.last_state = (sim_time, values)
        self.arrivals.append(arrival)

    def expected(self):
        if self.first_seq is None:
            return 0
        return self.last_seq - self.first_seq + 1

    def lost(self):
        return max(self.expected() - self.received + self.reordered, 0)

    def rate(self):
        if len(self.arrivals) < 2:
            return 0.0
        return (len(self.arrivals) - 1) / (self.arrivals[-1] - self.arrivals[0])

    def interval_jitter_ms(self):
        gaps = sorted((b - a) * 1000.0 for a, b in zip(self.arrivals, self.arrivals[1:]))
        if not gaps:
            return 0.0, 0.0
        return gaps[len(gaps) // 2], gaps[min(len(gaps) - 1, int(0.99 * len(gaps)))]


def decode_state(data):
    if len(data) != STATE_SIZE:
        return None
    magic, version, kind, seq, sim_time = HEADER.unpack_from(data)
    if magic != MAGIC or version != VERSION or kind != TYPE_STATE:
        return None
    return seq, sim_time, STATE.unpack_from(data, HEADER.size)


def encode_input(seq, elevator, aileron, rudder, throttle):
    return HEADER.pack(MAGIC, VERSION, TYPE_INPUT, seq, 0.0) + INPUT.pack(elevator, aileron, rudder, throttle)


def encode_autopilot(seq, mode, altitude, course, airspeed):
    return HEADER.pack(MAGIC, VERSION, TYPE_AUTOPILOT, seq, 0.0) + AUTOPILOT.pack(mode, altitude, course, airspeed)


def free_udp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def wait_until_ready(sock, timeout=10.0):
    sock.settimeout(timeout)
    sock.recvfrom(1024)


def describe(values):
    north, east, down = values[0:3]
    airspeed = values[13]
    throttle = values[19]
    return f"north {north:8.1f} m  east {east:7.1f} m  altitude {-down:6.1f} m  airspeed {airspeed:5.2f} m/s  throttle {throttle:.2f}"


def listen(sock, seconds, stats, send_input=None, server=None, progress=True):
    deadline = time.monotonic() + seconds
    next_input = time.monotonic()
    next_print = time.monotonic() + 1.0
    input_seq = 0
    sock.settimeout(0.05)
    while time.monotonic() < deadline:
        now = time.monotonic()
        if send_input is not None and server is not None and now >= next_input:
            sock.sendto(encode_input(input_seq, *send_input(now)), server)
            input_seq += 1
            next_input += 1.0 / 30.0
        try:
            data, _ = sock.recvfrom(1024)
        except socket.timeout:
            continue
        decoded = decode_state(data)
        if decoded is None:
            stats.rejected += 1
            continue
        stats.add(*decoded, time.monotonic())
        if progress and now >= next_print and stats.last_state:
            print(f"seq {stats.last_seq:6d}  sim {stats.last_state[0]:7.2f} s  {describe(stats.last_state[1])}")
            next_print += 1.0


def summarize(stats):
    p50, p99 = stats.interval_jitter_ms()
    print(f"received {stats.received}, lost {stats.lost()}, reordered {stats.reordered}, rejected {stats.rejected}")
    print(f"rate {stats.rate():.1f} Hz, packet interval p50 {p50:.2f} ms, p99 {p99:.2f} ms")


def run_listen(args):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("0.0.0.0", args.port))
        stats = Stats()
        sender = None
        if args.throttle is not None:
            sender = lambda _now: (args.elevator, 0.0, 0.0, args.throttle)
        listen(sock, args.seconds, stats, sender, ("127.0.0.1", args.server_port))
        summarize(stats)
        return 0 if stats.received > 0 else 1


def run_end_to_end(args):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        state_port = sock.getsockname()[1]
        input_port = free_udp_port()
        command = [args.spawn, "--state-port", str(state_port), "--input-port", str(input_port), "--duration", str(args.seconds + 2)]
        server = subprocess.Popen(command, stdout=subprocess.DEVNULL)
        try:
            stats = Stats()
            wait_until_ready(sock)
            sock.sendto(encode_autopilot(0, 0, MARKER_ALTITUDE, 0.0, 25.0), ("127.0.0.1", input_port))
            started = time.monotonic()
            commanded_throttle = 0.9
            sender = lambda now: (0.0, 0.0, 0.0, commanded_throttle) if now - started > args.seconds / 2 else None
            listen(sock, args.seconds, stats, lambda now: sender(now) or (0.0, 0.0, 0.0, 0.774), ("127.0.0.1", input_port), progress=False)
        finally:
            server.terminate()
            server.wait(timeout=5)
    summarize(stats)
    failures = []
    if stats.received < 0.8 * 60 * args.seconds:
        failures.append(f"expected about {60 * args.seconds} packets, got {stats.received}")
    if stats.lost() or stats.reordered or stats.rejected:
        failures.append("lost, reordered or rejected packets on localhost")
    if stats.last_state is None or abs(stats.last_state[1][19] - commanded_throttle) > 1e-6:
        failures.append("throttle echo does not match the pilot input")
    if stats.last_state is None or stats.last_state[1][20] != 0 or stats.last_state[1][21] != MARKER_ALTITUDE:
        failures.append("autopilot command was not echoed in the state stream")
    for failure in failures:
        print(f"FAIL: {failure}")
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(description="Receive and check fsim_server state packets.")
    parser.add_argument("--port", type=int, default=47800, help="UDP port to listen on")
    parser.add_argument("--server-port", type=int, default=47801, help="server input port")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--throttle", type=float, help="send pilot input with this throttle at 30 Hz")
    parser.add_argument("--elevator", type=float, default=0.0)
    parser.add_argument("--spawn", help="start this fsim_server binary and run the end-to-end check")
    args = parser.parse_args()
    return run_end_to_end(args) if args.spawn else run_listen(args)


if __name__ == "__main__":
    sys.exit(main())
