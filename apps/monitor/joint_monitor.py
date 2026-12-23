"""Standalone Booster T1 23DOF DDS subscriber and local read-only web monitor."""
# Direct python3 invocation also discovers the installed environment.
if __name__ == "__main__":
    from pathlib import Path as _Path
    import runpy as _runpy
    _runpy.run_path(str(_Path(__file__).resolve().parents[1] / "python_runtime.py"))["ensure_runtime"](__file__)

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time
from types import SimpleNamespace
from urllib.parse import parse_qs, urlsplit

if __package__:
    from .csv_recorder import CsvRecorder
    from .depth_preview import DepthPreview
    from .depth_recording import DepthRecorder
else:
    from csv_recorder import CsvRecorder
    from depth_preview import DepthPreview
    from depth_recording import DepthRecorder


# Booster T1 23DOF DDS joint order (matches booster::robot::b1::JointIndex and T1_23dof.xml).
JOINT_NAMES = [
    "AAHead_yaw", "Head_pitch",
    "Left_Shoulder_Pitch", "Left_Shoulder_Roll", "Left_Elbow_Pitch", "Left_Elbow_Yaw",
    "Right_Shoulder_Pitch", "Right_Shoulder_Roll", "Right_Elbow_Pitch", "Right_Elbow_Yaw",
    "Waist",
    "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw", "Left_Knee_Pitch",
    "Left_Ankle_Pitch", "Left_Ankle_Roll",
    "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw", "Right_Knee_Pitch",
    "Right_Ankle_Pitch", "Right_Ankle_Roll",
]


def _rpy_to_quaternion(rpy):
    cr, sr = math.cos(rpy[0] * 0.5), math.sin(rpy[0] * 0.5)
    cp, sp = math.cos(rpy[1] * 0.5), math.sin(rpy[1] * 0.5)
    cy, sy = math.cos(rpy[2] * 0.5), math.sin(rpy[2] * 0.5)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def _projected_gravity_from_rpy(rpy):
    r, p = rpy[0], rpy[1]
    return [math.sin(p), -math.sin(r) * math.cos(p), -math.cos(r) * math.cos(p)]


def read_imu(msg):
    """Read Booster ImuState (rpy/gyro/acc) and derive quaternion and projected gravity."""
    return read_imu_state(getattr(msg, "imu_state", None))


def read_imu_state(source):
    if source is None:
        return None

    def vector(names, size):
        for name in names:
            raw = getattr(source, name, None)
            if callable(raw):
                raw = raw()
            if raw is None:
                continue
            try:
                values = [float(v) for v in raw]
            except TypeError:
                continue
            if len(values) == size and all(math.isfinite(v) for v in values):
                return values
        return None

    rpy = vector(("rpy",), 3)
    quaternion = vector(("quaternion",), 4)
    projected_gravity = None
    if rpy is not None:
        if quaternion is None:
            quaternion = _rpy_to_quaternion(rpy)
        projected_gravity = _projected_gravity_from_rpy(rpy)
    elif quaternion is not None:
        norm = math.sqrt(sum(v * v for v in quaternion))
        if norm > 1e-9:
            w, x, y, z = [v / norm for v in quaternion]
            rpy = [
                math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
                math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
            ]
            projected_gravity = [
                2 * (w * y - x * z),
                -2 * (w * x + y * z),
                2 * (x * x + y * y) - 1,
            ]
    return {
        "quaternion": quaternion,
        "rpy": rpy,
        "gyroscope": vector(("gyro", "gyroscope"), 3),
        "accelerometer": vector(("acc", "accelerometer"), 3),
        "projected_gravity": projected_gravity,
    }


def read_motor_temperature(motor):
    """Read Booster uint8 temperature (or legacy 2-element list); absent/invalid values stay blank."""
    raw = getattr(motor, "temperature", None)
    if callable(raw):
        raw = raw()
    if raw is None:
        return [None, None]
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        value = float(raw)
        return [value if math.isfinite(value) else None, None]
    try:
        values = list(raw)
    except TypeError:
        return [None, None]
    result = []
    for index in range(2):
        try:
            value = float(values[index])
            result.append(value if math.isfinite(value) else None)
        except (IndexError, TypeError, ValueError, OverflowError):
            result.append(None)
    return result


def _get_field(obj, name, default=0.0):
    value = getattr(obj, name, default)
    return value() if callable(value) else value


def _motor_list(msg):
    for attr in ("motor_state_serial", "motor_state_parallel", "motor_state"):
        motors = getattr(msg, attr, None)
        if callable(motors):
            motors = motors()
        if motors and len(motors) > 0:
            return motors
    return ()


def _cmd_list(msg):
    cmds = getattr(msg, "motor_cmd", None)
    if callable(cmds):
        cmds = cmds()
    return cmds or ()


class JointMonitor:
    def __init__(self, host="127.0.0.1", port=8765, rate_hz=50, record_dir=None, preview_port=9871):
        if not math.isfinite(rate_hz) or rate_hz <= 0:
            raise ValueError("Joint monitor rate must be positive")
        self.period = 1.0 / rate_hz
        self.last_capture = None
        self.torso_imu = None
        self.torso_at = None
        self.torso_count = 0
        self.lock = threading.Lock()
        self.changed = threading.Condition(self.lock)
        self.stopping = threading.Event()
        self.snapshot = {"sample_id": 0, "simulation_time": 0, "joints": []}
        self.names = JOINT_NAMES
        self.command = None
        self.command_at = None
        self.target = None
        self.target_at = None
        self.dry_target = None
        self.dry_target_at = None
        self.enable = None
        self.enable_at = None
        self.started_at = time.monotonic()
        self.next_capture = self.started_at
        self.html = (Path(__file__).parent / "static" / "joint_monitor.html").read_bytes()
        self.recorder = CsvRecorder(record_dir or Path.home() / "logs", self.names)
        self.depth_preview = DepthPreview(preview_port, Path(__file__).resolve().parents[1] /
                                          "parkour/config/realsense_parkour.json")
        self.depth_recorder = DepthRecorder(self.depth_preview, self.recorder.directory)
        monitor = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/api/depth-recordings":
                    self.json_response(monitor.depth_recorder.status())
                    return
                if path == "/api/depth-recordings/download":
                    self.download_csv()
                    return
                if path == "/api/depth/config":
                    self.json_response(monitor.depth_preview.config())
                    return
                if path == "/api/depth":
                    try:
                        self.json_response(monitor.depth_preview.process(parse_qs(urlsplit(self.path).query)))
                    except ValueError as error:
                        self.json_response({"error": str(error)}, 400)
                    return
                if path == "/api/recordings":
                    self.json_response(monitor.recorder.status())
                    return
                if path == "/api/recordings/download":
                    self.download_csv()
                    return
                if path == "/api/stream":
                    self.stream()
                    return
                if path in ("/", "/index.html"):
                    content, mime = monitor.html, "text/html; charset=utf-8"
                elif path == "/api/joints":
                    with monitor.lock:
                        state = monitor.snapshot_locked()
                    content = json.dumps(state, allow_nan=False).encode()
                    mime = "application/json; charset=utf-8"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(content)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def json_response(self, state, code=200):
                content = json.dumps(state, allow_nan=False).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(content)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_POST(self):
                path = urlsplit(self.path).path
                if path not in ("/api/recordings/start", "/api/recordings/stop",
                                "/api/depth-recordings/start", "/api/depth-recordings/stop"):
                    self.send_error(404)
                    return
                origin = self.headers.get("Origin")
                if ((origin and urlsplit(origin).netloc != self.headers.get("Host")) or
                        self.headers.get("Content-Type", "").split(";")[0] != "application/json"):
                    self.json_response({"error": "仅接受同源 JSON 请求"}, 403)
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 <= length <= 1024:
                        raise ValueError("请求过大")
                    body = json.loads(self.rfile.read(length) or b'{}')
                    if not isinstance(body, dict):
                        raise ValueError('请求必须为 JSON 对象')
                    recorder = monitor.depth_recorder if path.startswith('/api/depth-recordings/') else monitor.recorder
                    if path.endswith("/start"):
                        if recorder is monitor.depth_recorder:
                            recorder.start(body.get('options', {}), body.get('fps', 5),
                                           body.get('video', False), body.get('color', 'gray'))
                        else:
                            recorder.start()
                    else:
                        recorder.stop()
                    self.json_response(recorder.status())
                except ValueError as error:
                    self.json_response({"error": str(error)}, 409)
                except OSError as error:
                    self.json_response({"error": str(error)}, 500)

            def download_csv(self):
                name = parse_qs(urlsplit(self.path).query).get("name", [None])[0]
                try:
                    depth = urlsplit(self.path).path.startswith('/api/depth-recordings/')
                    recorder = monitor.depth_recorder if depth else monitor.recorder
                    path = recorder.download_path(name)
                    with path.open('rb') as handle:
                        self.send_response(200)
                        self.send_header("Content-Type", (("video/mp4" if path.suffix == ".mp4" else "application/octet-stream") if depth else "text/csv; charset=utf-8"))
                        self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
                        self.send_header("Content-Length", str(path.stat().st_size))
                        self.send_header("Cache-Control", "no-store")
                        self.end_headers()
                        shutil.copyfileobj(handle, self.wfile)
                except FileNotFoundError:
                    self.send_error(404)
                except ValueError as error:
                    self.json_response({"error": str(error)}, 409)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *_):
                pass

            def stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                self.connection.settimeout(5)
                previous = -1
                try:
                    while not monitor.stopping.is_set():
                        with monitor.changed:
                            monitor.changed.wait_for(
                                lambda: monitor.stopping.is_set() or
                                monitor.snapshot["sample_id"] != previous, timeout=1)
                            if monitor.stopping.is_set():
                                break
                            previous = monitor.snapshot["sample_id"]
                            state = monitor.snapshot_locked()
                        content = json.dumps(state, allow_nan=False, separators=(",", ":"))
                        self.wfile.write(("data: " + content + "\n\n").encode())
                        self.wfile.flush()
                except (OSError, TimeoutError):
                    pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       name="joint-monitor", daemon=True)

    def start(self):
        self.depth_preview.start()
        self.thread.start()
        host, port = self.server.server_address[:2]
        print(f"Joint monitor: http://{host}:{port}", flush=True)

    def snapshot_locked(self):
        now = time.monotonic()
        state = dict(self.snapshot)
        state["age_ms"] = None if self.last_capture is None else round((now - self.last_capture) * 1000, 1)
        age = None if self.torso_at is None else (now - self.torso_at) * 1000
        state["torso_imu"] = {
            "topic": "rt/low_state",
            "age_ms": None if age is None else round(age, 1),
            "fresh": age is not None and age < 100 and self.torso_imu is not None,
            "valid": self.torso_imu is not None,
            "samples": self.torso_count,
            "data": self.torso_imu,
        }
        return state

    def on_command(self, msg):
        cmds = _cmd_list(msg)
        if len(cmds) < len(self.names):
            return
        command = [tuple(float(_get_field(m, k)) for k in ("q", "dq", "kp", "kd", "tau"))
                   for m in cmds[:len(self.names)]]
        if not all(math.isfinite(v) for motor in command for v in motor):
            return
        with self.lock:
            self.command = command
            self.command_at = time.monotonic()

    def on_state(self, msg):
        now = time.monotonic()
        motors = _motor_list(msg)
        if len(motors) < len(self.names):
            return
        with self.lock:
            if now < self.next_capture:
                return
            command = self.command
            command_fresh = self.command_at is not None and now - self.command_at < 0.5
            target = self.target
            target_fresh = self.target_at is not None and now - self.target_at < 0.5
            enable = self.enable
            enable_fresh = self.enable_at is not None and now - self.enable_at < 0.5
            dry_target = self.dry_target
            dry_run = self.dry_target_at is not None and now - self.dry_target_at < 0.5 and not (enable_fresh and enable[0])
        joints = []
        for i, name in enumerate(self.names):
            motor = motors[i]
            q = float(_get_field(motor, "q"))
            dq = float(_get_field(motor, "dq"))
            tau = float(_get_field(motor, "tau_est"))
            temperature = read_motor_temperature(motor)
            desired = dry_target if dry_run else target if target_fresh else command
            q_target, dq_target, kp, kd, _ = (
                desired[i] if desired is not None else (0, 0, 0, 0, 0))
            actual_command = command[i] if command is not None else (0, 0, 0, 0, 0)
            joints.append({
                "index": i, "name": name, "q": q, "dq": dq, "tau": tau,
                "temperature_0_c": temperature[0], "temperature_1_c": temperature[1],
                "q_target": q_target, "dq_target": dq_target,
                "kp": kp, "kd": kd, "error": q_target - q,
                "target_available": dry_run or target_fresh or command_fresh,
                "enabled": enable[i] if enable_fresh else None,
                "active": command_fresh and any(v != 0 for v in actual_command[2:]),
            })
        imu = read_imu(msg)
        state = {
            "sample_id": self.snapshot["sample_id"] + 1,
            "dry_run": dry_run,
            "simulation_time": now - self.started_at,
            "joints": joints,
            "output_enabled": enable[0] if enable_fresh else None,
            "imu": imu,
        }
        try:
            json.dumps(state, allow_nan=False)
        except ValueError:
            return
        with self.changed:
            self.snapshot = state
            self.last_capture = now
            self.torso_imu = imu
            self.torso_at = now
            self.torso_count += 1
            self.recorder.submit(self.snapshot_locked())
            slots = int((now - self.next_capture) / self.period) + 1
            self.next_capture += slots * self.period
            self.changed.notify_all()

    def on_target(self, msg):
        cmds = _cmd_list(msg)
        if len(cmds) < len(self.names):
            return
        target = [tuple(float(_get_field(m, k)) for k in ("q", "dq", "kp", "kd", "tau"))
                  for m in cmds[:len(self.names)]]
        if not all(math.isfinite(v) for motor in target for v in motor):
            return
        with self.lock:
            self.target = target
            self.target_at = time.monotonic()

    def on_enable(self, msg):
        cmds = _cmd_list(msg)
        if len(cmds) < len(self.names):
            return
        modes = [int(_get_field(m, "mode")) for m in cmds[:len(self.names)]]
        if any(mode not in (0, 1) for mode in modes):
            return
        with self.lock:
            self.enable = [mode == 1 for mode in modes]
            self.enable_at = time.monotonic()

    def on_dry_target(self, msg):
        cmds = _cmd_list(msg)
        if len(cmds) < len(self.names):
            return
        target = [tuple(float(_get_field(m, k)) for k in ("q", "dq", "kp", "kd", "tau"))
                  for m in cmds[:len(self.names)]]
        if not all(math.isfinite(v) for motor in target for v in motor):
            return
        with self.lock:
            self.dry_target = target
            self.dry_target_at = time.monotonic()

    def close(self):
        self.depth_recorder.stop()
        self.depth_preview.close()
        self.stopping.set()
        with self.changed:
            self.changed.notify_all()
        if self.thread.is_alive():
            self.server.shutdown()
            self.thread.join(timeout=2)
        self.server.server_close()
        self.recorder.stop()


def _find_monitor_bridge(explicit=None):
    if explicit is not None:
        path = Path(explicit).expanduser().resolve()
        if not path.is_file():
            raise SystemExit(f"Monitor bridge not found: {path}")
        return path
    root = Path(__file__).resolve().parents[2]
    for candidate in (root / "build/t1_monitor_bridge", root / "bin/t1_monitor_bridge"):
        if candidate.is_file():
            return candidate
    return None


def _dispatch_bridge_message(monitor, packet):
    kind = packet.get("t")
    if kind == "state":
        imu = packet["imu"]
        motors = [SimpleNamespace(q=m[0], dq=m[1], tau_est=m[2], temperature=m[3])
                  for m in packet["m"]]
        msg = SimpleNamespace(
            motor_state_serial=motors,
            imu_state=SimpleNamespace(rpy=imu["rpy"], gyro=imu["gyro"], acc=imu["acc"]),
        )
        monitor.on_state(msg)
    elif kind in ("cmd", "target", "dry_target", "enable"):
        cmds = [SimpleNamespace(q=m[0], dq=m[1], kp=m[2], kd=m[3], tau=m[4], mode=m[5])
                for m in packet["m"]]
        msg = SimpleNamespace(motor_cmd=cmds)
        if kind == "cmd":
            monitor.on_command(msg)
        elif kind == "target":
            monitor.on_target(msg)
        elif kind == "dry_target":
            monitor.on_dry_target(msg)
        elif kind == "enable":
            monitor.on_enable(msg)


def _run_cpp_bridge(monitor, bridge_path, domain, interface, rate):
    root = Path(__file__).resolve().parents[2]
    env = os.environ.copy()
    if not env.get("BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE"):
        profile = root / "fastdds_profile.xml"
        if profile.is_file():
            env["BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    process = subprocess.Popen(
        [str(bridge_path), "--domain", str(domain), "--interface", interface,
         "--rate", str(max(rate, 50.0))],
        stdout=subprocess.PIPE,
        text=True,
        bufsize=1,
        env=env,
    )
    try:
        monitor.start()
        print(f"Waiting for Booster T1 23DOF DDS data via {bridge_path.name} "
              f"(rt/low_state, domain={domain}, interface={interface}). Ctrl+C to exit.", flush=True)
        for line in process.stdout:
            line = line.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                packet = json.loads(line)
            except json.JSONDecodeError:
                continue
            _dispatch_bridge_message(monitor, packet)
        code = process.wait()
        if code not in (0, -2, -15):
            raise SystemExit(f"{bridge_path.name} exited with code {code}")
    except KeyboardInterrupt:
        pass
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def main():
    parser = argparse.ArgumentParser(description="Booster T1 23DOF standalone web joint monitor")
    parser.add_argument("--domain", type=int, default=1)
    parser.add_argument("--interface", default="lo")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--rate", type=float, default=50,
                        help="DDS sampling limit in Hz (default: 50)")
    parser.add_argument("--record-dir", type=Path,
                        help="CSV directory (default: ~/logs)")
    parser.add_argument("--preview-port", type=int, default=os.environ.get("T1_DEPTH_PREVIEW_PORT", "9871"),
                        help="Loopback UDP depth preview port (default: 9871; 0 disables)")
    parser.add_argument("--bridge", type=Path,
                        help="Path to t1_monitor_bridge C++ binary (auto-detected by default)")
    parser.add_argument("--backend", choices=("auto", "cpp", "python"), default="auto",
                        help="DDS subscriber backend (default: auto, prefers t1_monitor_bridge)")
    args = parser.parse_args()
    if args.domain < 0 or not 1 <= args.port <= 65535 or not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("domain must be nonnegative; rate must be positive; port must be 1..65535")
    if not 0 <= args.preview_port <= 65535:
        parser.error("preview-port must be 0..65535")

    monitor = JointMonitor(args.host, args.port, args.rate, args.record_dir, args.preview_port)
    bridge = None if args.backend == "python" else _find_monitor_bridge(args.bridge)
    if args.backend == "cpp" and bridge is None:
        monitor.close()
        raise SystemExit("Missing t1_monitor_bridge. Build it with: cmake --build build --target t1_monitor_bridge")

    if bridge is not None:
        try:
            _run_cpp_bridge(monitor, bridge, args.domain, args.interface, args.rate)
        finally:
            monitor.close()
        return

    try:
        import booster_robotics_sdk_python as booster_sdk
    except ImportError as error:
        monitor.close()
        raise SystemExit(
            "Neither t1_monitor_bridge nor booster_robotics_sdk_python was found. "
            "Build t1_monitor_bridge (cmake --build build) or install booster_robotics_sdk_python."
        ) from error

    subscribers = []
    try:
        booster_sdk.ChannelFactory.Instance().Init(args.domain, args.interface)
        low_state_sub = booster_sdk.B1LowStateSubscriber(monitor.on_state)
        low_state_sub.InitChannel()
        subscribers.append(low_state_sub)

        if hasattr(booster_sdk, "B1LowCmdSubscriber"):
            for topic, callback in (
                    ("rt/joint_ctrl", monitor.on_command),
                    ("rt/t1/reset_target", monitor.on_target),
                    ("rt/t1/dry_run_target", monitor.on_dry_target),
                    ("rt/t1/reset_enable", monitor.on_enable)):
                sub = booster_sdk.B1LowCmdSubscriber(topic, callback)
                sub.InitChannel()
                subscribers.append(sub)
        elif hasattr(booster_sdk, "ChannelSubscriber") and hasattr(booster_sdk, "LowCmd"):
            for topic, callback in (
                    ("rt/joint_ctrl", monitor.on_command),
                    ("rt/t1/reset_target", monitor.on_target),
                    ("rt/t1/dry_run_target", monitor.on_dry_target),
                    ("rt/t1/reset_enable", monitor.on_enable)):
                sub = booster_sdk.ChannelSubscriber(topic, booster_sdk.LowCmd, callback)
                sub.InitChannel()
                subscribers.append(sub)

        monitor.start()
        print(f"Waiting for Booster T1 23DOF DDS data (rt/low_state): domain={args.domain}, interface={args.interface}. Ctrl+C to exit.", flush=True)
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        for subscriber in subscribers:
            if hasattr(subscriber, "CloseChannel"):
                subscriber.CloseChannel()
            elif hasattr(subscriber, "Close"):
                subscriber.Close()
        monitor.close()


if __name__ == "__main__":
    main()
