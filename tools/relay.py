#!/usr/bin/env python3
"""Lets the lab PC's arm driver reach the runtime on this laptop, so the PC does only the serial work.

    python3 tools/relay.py --allow <PC's IP>            # laptop: :9097 -> 127.0.0.1:9095
    python3 tools/drive.py --host <laptop IP> --port 9097 --dry-run --verbose   # PC, in rx200_driver/

Only --allow addresses may connect: the gateway has no login, and whoever reaches it can command the arm.
"""
import argparse
import socket
import threading


def pipe(src: socket.socket, dst: socket.socket) -> None:
    try:
        while data := src.recv(65536):
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def handle(client: socket.socket, target: tuple[str, int]) -> None:
    try:
        upstream = socket.create_connection(target, timeout=3)
    except OSError as exc:
        print(f"runtime {target[0]}:{target[1]} not reachable: {exc}")
        client.close()
        return
    upstream.settimeout(None)
    threading.Thread(target=pipe, args=(upstream, client), daemon=True).start()
    pipe(client, upstream)


def serve(listen: socket.socket, allow: set[str], target: tuple[str, int]) -> None:
    while True:
        client, (ip, _) = listen.accept()
        if ip not in allow:
            print(f"refused {ip}")
            client.close()
            continue
        print(f"driver connected from {ip}")
        threading.Thread(target=handle, args=(client, target), daemon=True).start()


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--allow", action="append", required=True, metavar="IP", help="client address allowed to connect (repeatable)")
    p.add_argument("--listen-port", type=int, default=9097)
    p.add_argument("--target-port", type=int, default=9095, help="the runtime gateway on this machine")
    a = p.parse_args()
    listen = socket.create_server(("0.0.0.0", a.listen_port))
    print(f"relay :{a.listen_port} -> 127.0.0.1:{a.target_port}, allowed: {', '.join(a.allow)}")
    serve(listen, set(a.allow), ("127.0.0.1", a.target_port))


if __name__ == "__main__":
    main()
