#!/usr/bin/python3
"""
Firewall-safe External Control + Motion Socket bridge running under /usr/bin/python3.

On macOS with Application Firewall enabled, /usr/bin/python3 is allowed incoming
connections, whereas Homebrew/uv Python binaries may be blocked silently.
This tiny helper listens on:
  - 0.0.0.0:50002 (External Control URCap script upload)
  - 0.0.0.0:50003 (URScript request-response velocity stream)
and exchanges JSON/line commands over stdin/stdout with ur5e_wasd.py.
"""

import json
import socket
import sys
import threading
import time

SCRIPT_TEMPLATE = """def wasd_extctrl():
  textmsg("wasd_extctrl starting")
  if (not socket_open("{host_ip}", {motion_port}, "wasd")):
    popup("Could not connect to WASD controller on {host_ip}:{motion_port}", title="WASD Control", error=True)
    halt
  end
  moving = False
  while (True):
    if (not socket_send_line("?", "wasd")):
      stopl(1.5)
      break
    end
    d = socket_read_ascii_float(7, "wasd", 0.25)
    if (d[0] != 7):
      stopl(1.5)
      break
    end
    if (d[1] > 0.5):
      moving = True
      speedl([d[2], d[3], d[4], d[5], d[6], d[7]], 0.8, 0.04)
    else:
      if (moving):
        stopl(1.5)
        moving = False
      end
      sleep(0.02)
    end
  end
  stopl(1.5)
  socket_close("wasd")
end
wasd_extctrl()
"""


def emit(event: str, **kwargs: object) -> None:
    msg = {"event": event, **kwargs}
    sys.stdout.write(json.dumps(msg) + "\n")
    sys.stdout.flush()


def main() -> int:
    host_ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.100"
    ext_port = int(sys.argv[2]) if len(sys.argv) > 2 else 50002
    mot_port = int(sys.argv[3]) if len(sys.argv) > 3 else 50003

    cmd_lock = threading.Lock()
    state = {"active": 0, "vel": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "step_until": 0.0}
    stop_ev = threading.Event()

    def stdin_reader() -> None:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except Exception:
                continue
            if msg.get("cmd") == "quit":
                stop_ev.set()
                break
            with cmd_lock:
                state["active"] = 1 if msg.get("active") else 0
                state["vel"] = list(msg.get("vel", [0.0] * 6))[:6]
                dur = float(msg.get("dur", 0.0))
                state["step_until"] = (time.time() + dur) if dur > 0 else 0.0
        stop_ev.set()

    def extctrl_server() -> None:
        script_bytes = SCRIPT_TEMPLATE.format(host_ip=host_ip, motion_port=mot_port).encode("utf-8")
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.settimeout(0.5)
        srv.bind(("0.0.0.0", ext_port))
        srv.listen(4)
        emit("listening", ext_port=ext_port, mot_port=mot_port)
        try:
            while not stop_ev.is_set():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                try:
                    conn.sendall(script_bytes)
                    emit("extctrl_sent", addr=addr[0])
                except Exception as exc:
                    emit("error", message=f"50002 send: {exc}")
                finally:
                    try:
                        conn.close()
                    except Exception:
                        pass
        finally:
            srv.close()

    def motion_server() -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.settimeout(0.5)
        srv.bind(("0.0.0.0", mot_port))
        srv.listen(4)
        try:
            while not stop_ev.is_set():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(1.0)
                emit("motion_connected", addr=addr[0])
                try:
                    buf = b""
                    while not stop_ev.is_set():
                        try:
                            chunk = conn.recv(256)
                        except socket.timeout:
                            continue
                        if not chunk:
                            break
                        buf += chunk
                        while b"\n" in buf:
                            _req, buf = buf.split(b"\n", 1)
                            now = time.time()
                            with cmd_lock:
                                if state["step_until"] > 0.0 and now >= state["step_until"]:
                                    state["active"] = 0
                                    state["step_until"] = 0.0
                                    state["vel"] = [0.0] * 6
                                active = state["active"]
                                vel = state["vel"]
                            reply = f"({active}, {vel[0]:.5f}, {vel[1]:.5f}, {vel[2]:.5f}, {vel[3]:.5f}, {vel[4]:.5f}, {vel[5]:.5f})\n"
                            conn.sendall(reply.encode("utf-8"))
                except Exception as exc:
                    emit("error", message=f"50003 motion: {exc}")
                finally:
                    emit("motion_disconnected")
                    try:
                        conn.close()
                    except Exception:
                        pass
        finally:
            srv.close()

    t_in = threading.Thread(target=stdin_reader, daemon=True)
    t_ext = threading.Thread(target=extctrl_server, daemon=True)
    t_mot = threading.Thread(target=motion_server, daemon=True)
    t_in.start()
    t_ext.start()
    t_mot.start()

    while not stop_ev.is_set():
        time.sleep(0.1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
