#!/usr/bin/env python3
"""Interactive client for liralab_state_machine: type a command, see every line the C++ sends.

  python3 panel/cpp_client.py [host] [port]      (default 127.0.0.1 5026)

Commands: REGISTER <name>, RECORD [n], STOP_RECORD, FORCE, RUN, TARGET x;y;z;fz, TARE,
RECOVERY, RESUME, QUIT, EXIT. See panel/PROTOCOL.md. Ctrl-D or Ctrl-C to leave.
"""

import socket
import sys
import threading


def reader(sock):
    buf = b""
    while True:
        data = sock.recv(4096)
        if not data:
            print("\n[connection closed]")
            return
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            print("<<", line.decode(errors="replace"))


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 5026
    sock = socket.create_connection((host, port))
    print(f"connected to {host}:{port}")
    threading.Thread(target=reader, args=(sock,), daemon=True).start()
    try:
        for line in sys.stdin:
            line = line.strip()
            if line:
                sock.sendall((line + "\n").encode())
    except KeyboardInterrupt:
        pass
    sock.close()


if __name__ == "__main__":
    main()
