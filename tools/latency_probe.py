import argparse
import random
import socket
import struct
import subprocess
import sys
import time

from udp_client import Stats, decode_state, encode_input, free_udp_port

THROTTLE_SLOT = 19
FLOAT32 = struct.Struct("<f")


def as_float32(value):
    return FLOAT32.unpack(FLOAT32.pack(value))[0]


def marker(index):
    return as_float32(0.70 + (index % 100) * 0.001)


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def probe(sock, server, seconds, rate):
    stats = Stats()
    pending = {}
    latencies = []
    sent = 0
    deadline = time.monotonic() + seconds
    next_send = time.monotonic()
    sock.settimeout(0.002)
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_send:
            throttle = marker(sent)
            pending[throttle] = time.monotonic()
            sock.sendto(encode_input(sent, 0.0, 0.0, 0.0, throttle), server)
            sent += 1
            next_send += random.uniform(0.5, 1.5) / rate
        try:
            data, _ = sock.recvfrom(1024)
        except socket.timeout:
            continue
        arrival = time.monotonic()
        decoded = decode_state(data)
        if decoded is None:
            stats.rejected += 1
            continue
        stats.add(*decoded, arrival)
        echoed = decoded[2][THROTTLE_SLOT]
        sent_at = pending.pop(echoed, None)
        if sent_at is not None:
            latencies.append((arrival - sent_at) * 1000.0)
    return stats, sent, latencies


def report(stats, sent, latencies):
    print(f"inputs sent {sent}, echoes matched {len(latencies)}")
    print(f"state packets {stats.received}, lost {stats.lost()}, reordered {stats.reordered}, rejected {stats.rejected}")
    if latencies:
        print(f"input to echo  p50 {percentile(latencies, 0.50):.2f} ms  p99 {percentile(latencies, 0.99):.2f} ms  max {max(latencies):.2f} ms")


def main():
    parser = argparse.ArgumentParser(description="Measure the time from a pilot input packet to its echo in the state stream.")
    parser.add_argument("--spawn", help="start this fsim_server binary on free ports")
    parser.add_argument("--port", type=int, default=47800, help="state port when not spawning")
    parser.add_argument("--server-port", type=int, default=47801, help="input port when not spawning")
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--rate", type=float, default=20.0, help="input packets per second")
    args = parser.parse_args()

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        server_process = None
        if args.spawn:
            sock.bind(("127.0.0.1", 0))
            input_port = free_udp_port()
            command = [args.spawn, "--state-port", str(sock.getsockname()[1]), "--input-port", str(input_port), "--duration", str(args.seconds + 2)]
            server_process = subprocess.Popen(command, stdout=subprocess.DEVNULL)
            time.sleep(0.3)
        else:
            sock.bind(("0.0.0.0", args.port))
            input_port = args.server_port
        try:
            stats, sent, latencies = probe(sock, ("127.0.0.1", input_port), args.seconds, args.rate)
        finally:
            if server_process is not None:
                server_process.terminate()
                server_process.wait(timeout=5)
    report(stats, sent, latencies)
    return 0 if latencies else 1


if __name__ == "__main__":
    sys.exit(main())
