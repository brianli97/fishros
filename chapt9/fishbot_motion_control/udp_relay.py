"""Run with Windows Python to relay one ESP32's UDP traffic to WSL."""

import argparse
import ipaddress
import select
import socket
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distro", help="WSL distribution running the Agent")
    parser.add_argument("--wsl-ip", type=ipaddress.IPv4Address,
                        help="Override automatic WSL IPv4 discovery")
    parser.add_argument("--port", type=int, default=8888)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    if args.wsl_ip:
        wsl_ip = str(args.wsl_ip)
    else:
        command = ["wsl"]
        if args.distro:
            command.extend(["-d", args.distro])
        command.extend(["--", "hostname", "-I"])
        addresses = subprocess.check_output(command, text=True).split()
        wsl_ip = next((address for address in addresses if ":" not in address), None)
        if not wsl_ip:
            parser.error("No WSL IPv4 found; specify --wsl-ip")
        ipaddress.IPv4Address(wsl_ip)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as lan, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as upstream:
        lan.bind(("0.0.0.0", args.port))
        upstream.connect((wsl_ip, args.port))
        client = None
        print(f"Windows UDP {args.port} -> WSL {wsl_ip}:{args.port}", flush=True)
        try:
            while True:
                readable, _, _ = select.select([lan, upstream], [], [])
                for sock in readable:
                    try:
                        if sock is lan:
                            data, address = lan.recvfrom(65535)
                            if address != client:
                                print(f"ESP32 endpoint: {address}", flush=True)
                            client = address
                            upstream.send(data)
                        else:
                            data = upstream.recv(65535)
                            if client is not None:
                                lan.sendto(data, client)
                    except OSError as error:
                        print(f"UDP error: {error}", flush=True)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
