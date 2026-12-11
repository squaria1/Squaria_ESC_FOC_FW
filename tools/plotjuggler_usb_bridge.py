#!/usr/bin/env python3
"""Forward Squaria CSV telemetry from USB CDC to PlotJuggler's JSON/UDP source."""

import argparse
import csv
import json
import math
import os
import select
import socket
import sys


def encode_command(line):
    command = line.strip()
    if not command:
        return None
    try:
        payload = command.encode("ascii")
    except UnicodeEncodeError as error:
        raise ValueError("firmware commands must be ASCII") from error
    if len(payload) > 47:
        raise ValueError("firmware commands must be at most 47 ASCII bytes")
    return payload + b"\r\n"


def decode_record(header, row):
    if len(row) != len(header):
        raise ValueError(f"expected {len(header)} CSV fields, got {len(row)}")

    record = {}
    for name, text in zip(header, row):
        value = text.strip()
        if not value:
            continue
        number = float(value)
        if not math.isfinite(number):
            raise ValueError(f"non-finite value in {name}")
        if name == "time":
            record["timestamp"] = number
        else:
            record[name] = number

    if "timestamp" not in record:
        raise ValueError("CSV row has no timestamp")
    return record


def send_console_commands(port, pending):
    if not sys.stdin.isatty():
        return pending

    ready, _, _ = select.select([sys.stdin], [], [], 0)
    if ready:
        pending += os.read(sys.stdin.fileno(), 256)

    while b"\n" in pending:
        line, pending = pending.split(b"\n", 1)
        try:
            payload = encode_command(line.decode("utf-8").rstrip("\r"))
        except (UnicodeDecodeError, ValueError) as error:
            print(f"Command not sent: {error}", file=sys.stderr, flush=True)
            continue
        if payload:
            port.write(payload)
            print(f"> {payload[:-2].decode('ascii')}", file=sys.stderr, flush=True)
    return pending


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/ttyACM0", help="USB CDC device")
    parser.add_argument("--baud", type=int, default=115200, help="nominal CDC baud rate")
    parser.add_argument("--host", default="127.0.0.1", help="PlotJuggler UDP listen address")
    parser.add_argument("--udp-port", type=int, default=9870, help="PlotJuggler UDP port")
    args = parser.parse_args()

    import serial

    destination = (args.host, args.udp_port)
    print(
        f"Reading {args.device}; forwarding JSON/UDP to "
        f"{args.host}:{args.udp_port}. Waiting for telemetry CSV header...",
        file=sys.stderr,
        flush=True,
    )
    if sys.stdin.isatty():
        print(
            "Type firmware commands here: spin [rad/s], m <0-2> <rad/s>, "
            "rate <5-1000>, cap <1-400>, capdiv <1-200>, cal, stop.",
            file=sys.stderr,
            flush=True,
        )

    with serial.Serial(
        args.device,
        baudrate=args.baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=1,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    ) as port, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        port.dtr = True
        header = None
        skipped_rows = 0
        pending_command = b""

        while True:
            pending_command = send_console_commands(port, pending_command)
            line = port.readline()
            if not line:
                continue
            text = line.decode("utf-8", errors="replace").strip()
            if not text:
                continue

            try:
                row = next(csv.reader([text]))
            except csv.Error as error:
                skipped_rows += 1
                if skipped_rows % 100 == 1:
                    print(f"Skipping malformed CSV line: {error}", file=sys.stderr)
                continue

            if row and row[0].strip().lower() == "time":
                candidate = [field.strip() for field in row]
                fields = set(candidate)
                has_speed_fields = {"cmd0", "est0"} <= fields or {"cmd", "est"} <= fields
                if len(candidate) == len(fields) and "time" in fields and has_speed_fields:
                    header = candidate
                    print(f"CSV header accepted ({len(header)} columns).", file=sys.stderr, flush=True)
                else:
                    header = None
                    print("Ignoring unrecognized CSV header.", file=sys.stderr, flush=True)
                continue

            if header is None:
                continue
            if len(row) != len(header):
                print(f"[device] {text}", file=sys.stderr, flush=True)
                continue

            try:
                record = decode_record(header, row)
                payload = json.dumps(record, separators=(",", ":"), allow_nan=False).encode("utf-8")
            except (ValueError, json.JSONDecodeError) as error:
                skipped_rows += 1
                if skipped_rows % 100 == 1:
                    print(f"Skipping invalid telemetry row: {error}", file=sys.stderr)
                continue

            udp.sendto(payload, destination)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nUSB telemetry bridge stopped.", file=sys.stderr)
