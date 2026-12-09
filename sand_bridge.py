#!/usr/bin/python3
"""
Firewall-safe TCP bridge for UR5e Sand Art + built-in WASD jog (runs under /usr/bin/python3).

Listens on:
  - 0.0.0.0:50002 (External Control URCap script upload)
  - 0.0.0.0:50003 (URScript buffered motion queue & velocity control)

The URScript runs a 16-slot ring buffer in a background rx_worker() thread so
movel() blends never stall waiting on TCP round-trips.
"""

import collections
import json
import socket
import sys
import threading
import time
from typing import Deque, List

_Z32 = "[" + ", ".join(["0.0"] * 32) + "]"

SCRIPT_TEMPLATE = """def sand_extctrl():
  textmsg("sand_extctrl starting")
  if (not socket_open("{host_ip}", {motion_port}, "sand")):
    popup("Could not connect to Sand Art controller on {host_ip}:{motion_port}", title="Sand Art", error=True)
    halt
  end

  global CAP = 32
  global bcmd = {z16}
  global bx = {z16}
  global by = {z16}
  global bz = {z16}
  global brx = {z16}
  global bry = {z16}
  global brz = {z16}
  global bv = {z16}
  global ba = {z16}
  global br = {z16}
  global q_head = 0
  global q_tail = 0
  global q_count = 0
  global vel_mode = False
  global vx = 0.0
  global vy = 0.0
  global vz = 0.0
  global wx = 0.0
  global wy = 0.0
  global wz = 0.0
  global stop_req = False
  global free_req = False
  global conn_alive = True

  thread rx_worker():
    while (conn_alive):
      enter_critical
      qc = q_count
      exit_critical
      if (qc >= 24):
        sleep(0.012)
      else:
        if (not socket_send_line("?", "sand")):
          enter_critical
          conn_alive = False
          stop_req = True
          vel_mode = False
          q_count = 0
          exit_critical
          break
        end
        d = socket_read_ascii_float(10, "sand", 0.5)
        if (d[0] != 10):
          enter_critical
          conn_alive = False
          stop_req = True
          vel_mode = False
          q_count = 0
          exit_critical
          break
        end
        cmd = d[1]
        if (cmd > 4.5):
          enter_critical
          free_req = (cmd < 5.5)
          vel_mode = False
          q_count = 0
          q_head = 0
          q_tail = 0
          exit_critical
        elif (cmd > 3.5):
          enter_critical
          free_req = False
          vel_mode = False
          if (q_count < CAP):
            bcmd[q_tail] = 4.0
            bx[q_tail] = d[2]
            by[q_tail] = d[3]
            q_tail = q_tail + 1
            if (q_tail >= CAP):
              q_tail = 0
            end
            q_count = q_count + 1
          end
          exit_critical
        elif (cmd > 2.5):
          enter_critical
          free_req = False
          stop_req = True
          vel_mode = False
          q_count = 0
          q_head = 0
          q_tail = 0
          exit_critical
        elif (cmd > 1.5):
          enter_critical
          vel_mode = False
          if (q_count < CAP):
            bcmd[q_tail] = 2.0
            bx[q_tail] = d[2]
            by[q_tail] = d[3]
            bz[q_tail] = d[4]
            brx[q_tail] = d[5]
            bry[q_tail] = d[6]
            brz[q_tail] = d[7]
            bv[q_tail] = d[8]
            ba[q_tail] = d[9]
            br[q_tail] = d[10]
            q_tail = q_tail + 1
            if (q_tail >= CAP):
              q_tail = 0
            end
            q_count = q_count + 1
          end
          exit_critical
        elif (cmd > 0.5):
          enter_critical
          vel_mode = True
          vx = d[2]
          vy = d[3]
          vz = d[4]
          wx = d[5]
          wy = d[6]
          wz = d[7]
          exit_critical
        else:
          enter_critical
          vel_mode = False
          exit_critical
          sleep(0.006)
        end
      end
    end
  end

  th = run rx_worker()
  moving_vel = False
  in_freedrive = False

  while (conn_alive):
    do_stop = False
    do_vel = False
    do_wp = False
    do_free = False
    lcmd = 0.0
    lx = 0.0
    ly = 0.0
    lz = 0.0
    lrx = 0.0
    lry = 0.0
    lrz = 0.0
    lv = 0.05
    la = 0.8
    lr = 0.0

    enter_critical
    if (stop_req):
      do_stop = True
      stop_req = False
    elif (q_count > 0):
      do_wp = True
      lcmd = bcmd[q_head]
      lx = bx[q_head]
      ly = by[q_head]
      lz = bz[q_head]
      lrx = brx[q_head]
      lry = bry[q_head]
      lrz = brz[q_head]
      lv = bv[q_head]
      la = ba[q_head]
      lr = br[q_head]
      q_head = q_head + 1
      if (q_head >= CAP):
        q_head = 0
      end
      q_count = q_count - 1
    elif (vel_mode):
      do_vel = True
      lx = vx
      ly = vy
      lz = vz
      lrx = wx
      lry = wy
      lrz = wz
    elif (free_req):
      do_free = True
    end
    exit_critical

    if (do_stop):
      if (in_freedrive):
        end_freedrive_mode()
        in_freedrive = False
      end
      stopl(1.5)
      moving_vel = False
      sleep(0.03)
    elif (do_wp):
      if (in_freedrive):
        end_freedrive_mode()
        in_freedrive = False
      end
      if (moving_vel):
        stopl(1.5)
        moving_vel = False
      end
      if (lcmd > 3.5):
        pin = floor(lx + 0.5)
        val = (ly > 0.5)
        if (pin < 10):
          set_standard_digital_out(pin, val)
        elif (pin < 20):
          set_configurable_digital_out(pin - 10, val)
        else:
          set_tool_digital_out(pin - 20, val)
        end
      else:
        movel(p[lx, ly, lz, lrx, lry, lrz], la, lv, 0, lr)
      end
    elif (do_vel):
      if (in_freedrive):
        end_freedrive_mode()
        in_freedrive = False
      end
      moving_vel = True
      speedl([lx, ly, lz, lrx, lry, lrz], 0.30, 0.08)
    elif (do_free):
      if (moving_vel):
        stopl(0.9)
        moving_vel = False
      end
      if (not in_freedrive):
        freedrive_mode()
        in_freedrive = True
      end
      sleep(0.03)
    else:
      if (in_freedrive):
        end_freedrive_mode()
        in_freedrive = False
      end
      if (moving_vel):
        stopl(0.9)
        moving_vel = False
      end
      sleep(0.008)
    end
  end

  kill th
  if (in_freedrive):
    end_freedrive_mode()
  end
  stopl(1.5)
  socket_close("sand")
end
sand_extctrl()
"""


def emit(event: str, **kwargs: object) -> None:
    sys.stdout.write(json.dumps({"event": event, **kwargs}) + "\n")
    sys.stdout.flush()


def main() -> int:
    host_ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.100"
    ext_port = int(sys.argv[2]) if len(sys.argv) > 2 else 50002
    mot_port = int(sys.argv[3]) if len(sys.argv) > 3 else 50003

    lock = threading.Lock()
    stop_ev = threading.Event()
    queue: Deque[List[float]] = collections.deque()
    state = {
        "mode": "idle",  # idle, speedl, stop
        "vel": [0.0] * 6,
    }

    def stdin_reader() -> None:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except Exception:
                continue
            cmd = msg.get("cmd")
            if cmd == "quit":
                stop_ev.set()
                break
            with lock:
                if cmd == "idle":
                    state["mode"] = "idle"
                    state["vel"] = [0.0] * 6
                elif cmd == "stop":
                    queue.clear()
                    state["mode"] = "stop"
                    state["vel"] = [0.0] * 6
                elif cmd == "speedl":
                    queue.clear()
                    state["mode"] = "speedl"
                    state["vel"] = [float(x) for x in msg.get("vel", [0.0] * 6)[:6]]
                elif cmd == "freedrive":
                    queue.clear()
                    state["mode"] = "freedrive"
                    state["vel"] = [0.0] * 6
                elif cmd == "end_freedrive":
                    state["mode"] = "end_freedrive"
                elif cmd == "enqueue":
                    for wp in msg.get("waypoints", []):
                        queue.append((2, [float(x) for x in wp[:9]]))
                elif cmd == "set_do":
                    pin = float(msg.get("pin", 0))
                    val = 1.0 if msg.get("state") else 0.0
                    queue.append((4, [pin, val, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
                elif cmd == "clear_queue":
                    queue.clear()
        stop_ev.set()

    def extctrl_server() -> None:
        script_bytes = SCRIPT_TEMPLATE.format(host_ip=host_ip, motion_port=mot_port, z16=_Z32).encode("utf-8")
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.settimeout(0.5)
            srv.bind(("0.0.0.0", ext_port))
            srv.listen(4)
        except Exception as exc:
            emit("bind_failed", port=ext_port, message=str(exc))
            return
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
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.settimeout(0.5)
            srv.bind(("0.0.0.0", mot_port))
            srv.listen(4)
        except Exception as exc:
            emit("bind_failed", port=mot_port, message=str(exc))
            return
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
                            with lock:
                                if state["mode"] == "stop":
                                    vals = (3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                                    state["mode"] = "idle"
                                elif state["mode"] == "speedl":
                                    v = state["vel"]
                                    vals = (1, v[0], v[1], v[2], v[3], v[4], v[5], 0.0, 0.0, 0.0)
                                elif state["mode"] == "freedrive":
                                    vals = (5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                                elif state["mode"] == "end_freedrive":
                                    vals = (6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                                    state["mode"] = "idle"
                                elif queue:
                                    qcmd, wp = queue.popleft()
                                    vals = (qcmd, wp[0], wp[1], wp[2], wp[3], wp[4], wp[5], wp[6], wp[7], wp[8])
                                    rem = len(queue)
                                    emit("wp_progress", remaining=rem)
                                    if rem == 0:
                                        emit("queue_empty")
                                else:
                                    vals = (0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                            reply = "(" + ", ".join(f"{x:.5f}" if isinstance(x, float) else str(x) for x in vals) + ")\n"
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
