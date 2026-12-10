#!/usr/bin/env python3
"""Print ITM stimulus port 0 from an ST-Link SWO capture."""

import signal
import socket
import subprocess
import sys
import time

TRACE_PORT = 18765
TRACECLK_HZ = 168_000_000
SWO_HZ = 2_000_000


class ItmPort0:
    def __init__(self):
        self.pending = bytearray()

    def feed(self, data):
        self.pending.extend(data)
        text = bytearray()
        index = 0
        while index < len(self.pending):
            header = self.pending[index]
            if header in (0x00, 0x70, 0x80):
                index += 1
                continue
            size_code = header & 0x07
            if size_code == 0:
                index += 1
                continue
            nbytes = {1: 1, 2: 2, 3: 4}.get(size_code)
            if nbytes is None or index + 1 + nbytes > len(self.pending):
                break
            if (header >> 3) == 0:
                text.extend(self.pending[index + 1 : index + 1 + nbytes])
            index += 1 + nbytes
        del self.pending[:index]
        return text


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: swo_printf.py <openocd> <scripts-dir>")
    openocd, scripts = sys.argv[1], sys.argv[2]
    command = [
        openocd,
        "-s",
        scripts,
        "-f",
        "interface/stlink.cfg",
        "-c",
        "transport select swd",
        "-c",
        "adapter speed 4000",
        "-f",
        "target/stm32g4x.cfg",
        "-c",
        "init",
        "-c",
        (
            "stm32g4x.tpiu configure -protocol uart -formatter off "
            f"-traceclk {TRACECLK_HZ} -pin-freq {SWO_HZ} -output :{TRACE_PORT}"
        ),
        "-c",
        "stm32g4x.tpiu enable",
    ]
    process = subprocess.Popen(command)
    stop = {"done": False}

    def request_stop(_signum, _frame):
        stop["done"] = True
        process.terminate()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    client = None
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline and process.poll() is None and not stop["done"]:
        try:
            client = socket.create_connection(("127.0.0.1", TRACE_PORT), timeout=0.2)
            break
        except OSError:
            time.sleep(0.1)
    if client is None:
        process.terminate()
        sys.exit("ST-Link SWO trace port did not open. Is another debug session using the probe?")

    client.settimeout(0.5)
    decoder = ItmPort0()
    try:
        while process.poll() is None and not stop["done"]:
            try:
                chunk = client.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                break
            text = decoder.feed(chunk)
            if text:
                sys.stdout.buffer.write(text)
                sys.stdout.buffer.flush()
    finally:
        client.close()
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()


if __name__ == "__main__":
    main()
