#!/usr/bin/env python3
"""Run real TCP/ARP tests in disposable Linux network namespaces, never the host LAN."""
import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
import threading
import time


HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
CASES = ("different-ports", "unique", "duplicate-mac", "duplicate-ip")


def command(*args):
    return subprocess.run(args, check=True, text=True, capture_output=True).stdout


def ip(*args):
    return command("ip", *map(str, args))


def inside(pid, *args):
    return command("nsenter", "-t", str(pid), "-n", *map(str, args))


def wait_namespace(process):
    deadline = time.monotonic() + 3
    own = os.readlink("/proc/self/ns/net")
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("unshare child exited")
        if os.readlink(f"/proc/{process.pid}/ns/net") != own:
            return
        time.sleep(0.01)
    raise TimeoutError("child did not enter its network namespace")


class Capture:
    def __init__(self, path):
        self.socket = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
        self.socket.bind(("pc0", 0))
        self.socket.settimeout(0.1)
        self.file = path.open("wb")
        self.file.write(struct.pack("<IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        self.stop = threading.Event()
        self.counts = {"arp": 0, "tcp": 0, "syn": 0, "rst": 0, "fin": 0}
        self.identities = set()
        self.thread = threading.Thread(target=self.read)
        self.error = None

    def read(self):
        try:
            while not self.stop.is_set():
                try:
                    frame = self.socket.recv(65535)
                except socket.timeout:
                    continue
                stamp = time.time()
                self.file.write(struct.pack("<IIII", int(stamp), int(stamp % 1 * 1e6),
                                            len(frame), len(frame)) + frame)
                kind = frame[12:14]
                if kind == b"\x08\x06" and len(frame) >= 42:
                    self.counts["arp"] += 1
                    self.identities.add((socket.inet_ntoa(frame[28:32]), frame[22:28].hex(":")))
                if kind == b"\x08\x00" and len(frame) >= 54 and frame[23] == 6:
                    self.counts["tcp"] += 1
                    offset = 14 + (frame[14] & 15) * 4
                    flags = frame[offset + 13]
                    for name, mask in (("syn", 2), ("rst", 4), ("fin", 1)):
                        self.counts[name] += bool(flags & mask)
        except Exception as error:
            self.error = error

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join()
        self.socket.close()
        self.file.close()
        if self.error:
            raise self.error


def observe(address, port, device, diagnostic=False):
    result = {"endpoint": f"{address}:{port}", "frames": 0, "bad": 0, "wrong_device": 0}
    intervals, previous = [], None
    try:
        with socket.create_connection((address, port), timeout=1.5) as client:
            client.settimeout(0.3)
            if diagnostic:
                client.sendall(b"status\r\n")
            deadline, buffer, received = time.monotonic() + 3, b"", b""
            while time.monotonic() < deadline:
                try:
                    data = client.recv(8192)
                except socket.timeout:
                    continue
                if not data:
                    break
                received += data
                buffer += data
                if diagnostic:
                    continue
                while b"\r\n" in buffer:
                    line, buffer = buffer.split(b"\r\n", 1)
                    result["frames"] += 1
                    try:
                        body, checksum = line[1:].split(b"*")
                        actual = 0
                        for value in body:
                            actual ^= value
                        if not line.startswith(b"$GPGGA,") or checksum != f"{actual:02X}".encode():
                            raise ValueError("NMEA/checksum")
                        fields = body.split(b",")
                        if fields[2] != f"4807.{device}380".encode():
                            result["wrong_device"] += 1
                    except (ValueError, IndexError):
                        result["bad"] += 1
                    now = time.monotonic()
                    if previous is not None:
                        intervals.append((now - previous) * 1000)
                    previous = now
            result["trailing_bytes"] = len(buffer) if not diagnostic else 0
            if diagnostic:
                result["status_ok"] = b"Rev.4.1 TX:" in received and b"S7 gen=" in received
                result["bytes"] = len(received)
            elif intervals:
                result["mean_ms"] = round(sum(intervals) / len(intervals), 2)
                result["max_ms"] = round(max(intervals), 2)
    except OSError as error:
        result["error"] = str(error)
    return result


def check_observations(observations):
    for index in range(3):
        nmea, diag = observations[index * 2:index * 2 + 2]
        if (nmea["frames"] < 15 or nmea["bad"] or nmea["wrong_device"]
                or "error" in nmea or not diag.get("status_ok")):
            raise RuntimeError(f"TCP/NMEA test failed for GPS {index}")


def collect(devices):
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        jobs = [pool.submit(observe, device["ip"], device[key], index, key == "diag")
                for index, device in enumerate(devices) for key in ("nmea", "diag")]
        return [job.result() for job in jobs]


def stop_processes(processes):
    for process in reversed(processes):
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        if process.stdout:
            process.stdout.close()


def local_test(binary, output):
    """Verify the host adapter only; this deliberately does not test IP/MAC isolation."""
    devices, processes = [], []
    try:
        for index in range(3):
            # Reserve both ports until immediately before starting the firmware host.
            with socket.socket() as nmea, socket.socket() as diag:
                nmea.bind(("127.0.0.1", 0))
                diag.bind(("127.0.0.1", 0))
                device = {"ip": "127.0.0.1", "nmea": nmea.getsockname()[1],
                          "diag": diag.getsockname()[1]}
            process = subprocess.Popen(
                [str(binary), device["ip"], str(device["nmea"]), str(device["diag"]), str(index)],
                stdout=subprocess.PIPE, text=True)
            processes.append(process)
            ready, _, _ = select.select([process.stdout], [], [], 3)
            if not ready or process.stdout.readline().strip() != "READY":
                raise RuntimeError(f"Local firmware host {index} did not start")
            devices.append(device)
        observations = collect(devices)
        result = {"case": "localhost-adapter-only", "devices": devices,
                  "observations": observations, "tests_distinct_ip_mac": False}
        (output / "localhost.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        check_observations(observations)
        if any(process.poll() is not None for process in processes):
            raise RuntimeError("Local firmware host exited unexpectedly")
    finally:
        stop_processes(processes)


def isolated(args):
    if (os.readlink("/proc/self/ns/net") == args.parent_netns
            or os.readlink(f"/proc/{os.getppid()}/ns/net") != args.parent_netns):
        raise RuntimeError("Refusing to modify the caller's network namespace")
    output = Path(args.output)
    processes = []
    logs = []
    devices = []
    try:
        ip("link", "set", "lo", "up")
        ip("link", "add", "pc0", "type", "bridge")
        ip("link", "set", "pc0", "address", "02:00:00:00:00:01")
        ip("addr", "add", "192.0.2.1/24", "dev", "pc0")
        ip("link", "set", "pc0", "up")
        for index in range(3):
            namespace = subprocess.Popen(["unshare", "--net", "sleep", "60"])
            processes.append(namespace)
            wait_namespace(namespace)
            address = f"192.0.2.{11 if args.case == 'duplicate-ip' else 11 + index}"
            mac = "de:ad:be:ef:fe:ed" if args.case == "duplicate-mac" else f"02:00:00:00:00:{11 + index:02x}"
            nmea = 15919 + (index * 10 if args.case == "different-ports" else 0)
            diag = nmea + 1
            ip("link", "add", f"pc{index + 1}", "type", "veth", "peer", "name", f"gps{index}")
            ip("link", "set", f"gps{index}", "netns", namespace.pid)
            ip("link", "set", f"pc{index + 1}", "master", "pc0")
            ip("link", "set", f"pc{index + 1}", "up")
            inside(namespace.pid, "ip", "link", "set", "lo", "up")
            inside(namespace.pid, "ip", "link", "set", f"gps{index}", "address", mac)
            inside(namespace.pid, "ip", "addr", "add", address + "/24", "dev", f"gps{index}")
            inside(namespace.pid, "ip", "link", "set", f"gps{index}", "up")
            error_log = (output / f"{args.case}-gps{index}.log").open("w")
            logs.append(error_log)
            firmware = subprocess.Popen(
                ["nsenter", "-t", str(namespace.pid), "-n", args.binary,
                 address, str(nmea), str(diag), str(index)],
                stdout=subprocess.PIPE, stderr=error_log, text=True)
            processes.append(firmware)
            ready, _, _ = select.select([firmware.stdout], [], [], 3)
            if not ready or firmware.stdout.readline().strip() != "READY":
                raise RuntimeError(f"GPS {index} did not start; see its log")
            devices.append({"ip": address, "mac": mac, "nmea": nmea, "diag": diag})
        with Capture(output / f"{args.case}.pcap") as capture:
            observations = collect(devices)
        for process in processes[1::2]:
            if process.poll() is not None:
                raise RuntimeError(f"Firmware exited unexpectedly: {process.returncode}")
        result = {"case": args.case, "devices": devices, "observations": observations,
                  "packets": capture.counts, "arp_sources": sorted(capture.identities),
                  "links": json.loads(ip("-j", "-s", "link", "show")),
                  "neighbors": json.loads(ip("-j", "neigh", "show")),
                  "routes": json.loads(ip("-j", "route", "show"))}
        (output / f"{args.case}.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps({key: value for key, value in result.items()
                          if key not in ("links", "neighbors", "routes")}, indent=2))
        if args.case in ("unique", "different-ports"):
            check_observations(observations)
            if not capture.counts["arp"] or not capture.counts["tcp"]:
                raise RuntimeError("No ARP/TCP captured: network test is not valid")
        # Collision outcomes depend on ARP/FDB timing: record, do not fake a guaranteed failure.
    finally:
        stop_processes(processes)
        for log in logs:
            log.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, help="Artifact directory outside the repository")
    parser.add_argument("--case", choices=CASES)
    parser.add_argument("--local-test", action="store_true",
                        help="Test adapter on localhost only, WITHOUT different IPs/MACs or capture")
    parser.add_argument("--binary")
    parser.add_argument("--parent-netns", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.parent_netns:
        isolated(args)
        return
    if sys.platform != "linux" or (not args.local_test and os.geteuid() != 0):
        raise RuntimeError("Linux root with network namespace/CAP_NET_ADMIN/CAP_NET_RAW access required")
    output = Path(args.output).resolve()
    if output == REPO or REPO in output.parents:
        raise ValueError("Choose an artifact directory outside the repository")
    output.mkdir(parents=True, exist_ok=True)
    binary = output / "FirmwareHost"
    command("g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pthread",
            "-DARDUINO_ADAFRUIT_METRO_RP2040", "-DARDUINO_ARCH_RP2040",
            "-I" + str(REPO / "firmware/tests/rev41-stubs"),
            "-I" + str(REPO / "firmware/tests/stubs"),
            str(HERE / "FirmwareHost.cpp"), "-o", str(binary))
    if args.local_test:
        if args.case:
            raise ValueError("--local-test cannot be combined with --case")
        local_test(binary, output)
        return
    for case in (args.case,) if args.case else CASES:
        subprocess.run(["unshare", "--net", sys.executable, str(Path(__file__).resolve()),
                        "--parent-netns", os.readlink("/proc/self/ns/net"), "--case", case,
                        "--binary", str(binary), "--output", str(output)], check=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        if isinstance(error, subprocess.CalledProcessError) and error.stderr:
            print(error.stderr, file=sys.stderr)
        sys.exit(1)
