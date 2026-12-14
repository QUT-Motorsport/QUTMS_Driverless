"""browser page to start and disturb sim runs

ros2 run sim_orchestrator orchestrator, then open http://localhost:8090
"""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_path

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

from mppi_controller.msg import MppiStats
from vehicle_dynamics_sim.msg import Perturb, VehicleState

from std_srvs.srv import Trigger

SAVE = Path.home() / ".ros" / "sim_orchestrator.json"
LOG = Path.home() / ".ros" / "sim_orchestrator.log"

MAP_ERRORS = {
    "false_cones": ("map_false_cones", 6),
    "swapped_colours": ("map_swapped_colours", 4),
    "outside_clusters": ("map_outside_clusters", 3),
    "outside_isolated": ("map_outside_isolated", 20),
    "outside_patterns": ("map_outside_patterns", 10),
}

LIVE = {
    "max_speed": ("mppi_controller_node", "max_speed", float),
    "boundary_margin": ("mppi_controller_node", "boundary_margin", float),
    "latency": ("mppi_controller_node", "latency", float),
    "recover_gain": ("mppi_controller_node", "recover_gain", float),
    "emergency_stop": ("mppi_controller_node", "emergency_stop", int),
    "command_delay": ("vehicle_dynamics_sim", "command_delay", float),
    "target_speed": ("vehicle_dynamics_sim", "target_speed", float),
    "real_time_factor": ("vehicle_dynamics_sim", "real_time_factor", float),
    "auto_reset": ("vehicle_dynamics_sim", "auto_reset", bool),
}

STYLES = {
    "normal": {
        "w_lateral": 0.5,
        "lat_accel": 11.0,
        "brake_decel": 10.0,
        "max_sideslip": 0.08,
        "boundary_margin": 0.3,
        "margin_per_speed": 0.02,
        "latency": 0.03,
        "solve_budget": 0.02,
    },
    "racing": {
        "w_lateral": 0.0,
        "lat_accel": 13.5,
        "brake_decel": 11.0,
        "max_sideslip": 0.12,
        "boundary_margin": 0.3,
        "margin_per_speed": 0.0,
        "latency": 0.05,
        "solve_budget": 0.03,
    },
}

DEFAULTS = {
    # needs a restart
    "track": "trackdrive_2026_01_16_a",
    "vehicle": os.environ.get("QUTMS_VEHICLE", "qev6"),
    "tyre_dir": os.environ.get("QUTMS_TYRE_DIR", ""),
    "controller": "mppi",  # mppi or pursuit
    "corridor": True,
    "corridor_centre": "trace",
    "compute": "full",  # full or lattepanda_sigma
    "foxglove": True,
    "lidar": False,
    "map": {k: {"on": False, "n": n} for k, (_, n) in MAP_ERRORS.items()},
    "map_seed": 1,
    # applied live
    "style": "normal",
    "max_speed": 20.0,
    "boundary_margin": 0.3,
    "latency": 0.03,
    "recover_gain": 1.5,
    "emergency_stop": 1,
    "command_delay": 0.0,
    "target_speed": 12.0,
    "real_time_factor": 1.0,
    "auto_reset": True,
}
RESTART = [
    "track",
    "vehicle",
    "tyre_dir",
    "controller",
    "corridor",
    "corridor_centre",
    "compute",
    "foxglove",
    "lidar",
    "map",
    "map_seed",
]


def workspace():
    try:
        return Path(get_package_prefix("sim_orchestrator")).parents[1]
    except PackageNotFoundError:
        return Path.cwd()


def tracks():
    names = set()
    dirs = []
    try:
        dirs.append(get_package_share_path("vehicle_dynamics_sim") / "tracks")
    except PackageNotFoundError:
        pass
    try:
        dirs.append(get_package_share_path("qutms_sim") / "worlds")
    except PackageNotFoundError:
        dirs.append(workspace() / "src" / "QUTMS_AV_Sim" / "qutms_sim" / "worlds")
    for d in dirs:
        if d.is_dir():
            names.update(p.stem for p in d.glob("*.csv"))
    return sorted(names, key=lambda n: (not n.startswith("trackdrive"), n))


def vehicles():
    try:
        d = get_package_share_path("vehicle_config") / "vehicles"
    except PackageNotFoundError:
        d = workspace() / "src" / "common" / "vehicle_config" / "vehicles"
    return sorted(p.name for p in d.iterdir() if p.is_dir()) if d.is_dir() else ["qev6"]


class Orchestrator(Node):
    def __init__(self):
        super().__init__("sim_orchestrator")
        self.lock = threading.Lock()
        self.settings = json.loads(json.dumps(DEFAULTS))
        if SAVE.exists():
            try:
                saved = json.loads(SAVE.read_text())
                self.settings.update({k: v for k, v in saved.items() if k in DEFAULTS})
                for k in MAP_ERRORS:
                    self.settings["map"].setdefault(k, DEFAULTS["map"][k])
            except (OSError, ValueError):
                pass
        self.running = None
        self.proc = None
        self.state = "stopped"
        self.started = 0.0
        self.log = deque(maxlen=200)
        self.events = deque(maxlen=30)
        self.reset_stats()

        self.perturb_pub = self.create_publisher(Perturb, "vehicle_dynamics/perturb", 10)
        self.reset_cli = self.create_client(Trigger, "vehicle_dynamics/reset")
        self.params = {n: AsyncParameterClient(self, n) for n in {v[0] for v in LIVE.values()}}
        self.create_subscription(MppiStats, "mppi/stats", self.on_stats, 10)
        self.create_subscription(VehicleState, "vehicle_dynamics/state", self.on_state, 10)

    def reset_stats(self):
        self.stats = {
            "speed": 0.0,
            "offset": 0.0,
            "max_offset": 0.0,
            "emergency": 0,
            "recovering": 0,
            "solve": deque(maxlen=60),
            "planned": 0.0,
            "updates": 0,
            "resets": 0,
            "last": 0.0,
            "mode": "",
        }

    def on_stats(self, m):
        with self.lock:
            s = self.stats
            s["offset"] = m.lateral_offset
            s["max_offset"] = max(s["max_offset"], abs(m.lateral_offset))
            s["emergency"] += int(m.emergency)
            s["recovering"] += int(m.recovering)
            s["solve"].append(m.solve_time * 1000)
            s["planned"] = m.planned_speed
            s["updates"] += 1
            s["last"] = time.time()
            s["mode"] = (
                "emergency stop"
                if m.emergency
                else "recovering"
                if m.recovering
                else "fallback"
                if m.fallback
                else "driving"
            )

    def on_state(self, m):
        with self.lock:
            self.stats["speed"] = m.speed

    def command(self, s):
        sigma = workspace() / "tools" / "compute_profiles" / "lattepanda_sigma.sh"
        args = {
            "track": s["track"],
            "tyre_dir": s["tyre_dir"],
            "foxglove": str(s["foxglove"]).lower(),
            "real_time_factor": s["real_time_factor"],
            "command_delay": s["command_delay"],
            "map_seed": s["map_seed"],
            "lidar": str(s.get("lidar", False)).lower(),
        }
        for k, (param, _) in MAP_ERRORS.items():
            e = s["map"][k]
            args[param] = int(e["n"]) if e["on"] else 0
        if s["controller"] == "mppi":
            args.update(
                {
                    "max_speed": s["max_speed"],
                    "cones_topic": "vehicle_dynamics/cones" if s["corridor"] else "''",
                    "corridor_centre": s["corridor_centre"],
                }
            )
            if s["compute"] == "lattepanda_sigma":
                args.update({"prefix": str(sigma), "threads": 15})
            cmd = ["ros2", "launch", "mppi_controller", "mppi_sim.launch.py"]
        else:
            args["target_speed"] = s["target_speed"]
            cmd = ["ros2", "launch", "vehicle_dynamics_sim", "sim.launch.py"]
        return cmd + [f"{k}:={v}" for k, v in args.items()]

    def start(self):
        self.stop()
        with self.lock:
            s = json.loads(json.dumps(self.settings))
        cmd = self.command(s)
        env = dict(os.environ, QUTMS_VEHICLE=s["vehicle"], QUTMS_TYRE_DIR=s["tyre_dir"])
        LOG.parent.mkdir(parents=True, exist_ok=True)
        out = open(LOG, "w")
        out.write(" ".join(cmd) + "\n")
        out.flush()
        self.proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        with self.lock:
            self.running = {k: s[k] for k in RESTART}
            self.state = "running"
            self.started = time.time()
            self.reset_stats()
            self.log.clear()
            self.event(f"started {s['track']} with {'MPPI' if s['controller'] == 'mppi' else 'pure pursuit'}")
        threading.Thread(target=self.follow_log, args=(self.proc,), daemon=True).start()
        threading.Thread(target=self.apply_live_when_up, args=(self.proc,), daemon=True).start()

    def stop(self):
        p = self.proc
        if p is None or p.poll() is not None:
            self.proc = None
            return
        with self.lock:
            self.state = "stopping"
        for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            try:
                p.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
        with self.lock:
            self.proc = None
            self.running = None
            self.state = "stopped"
            self.event("stopped")

    def follow_log(self, proc):
        with open(LOG, errors="replace") as f:
            while True:
                line = f.readline()
                if not line:
                    if proc.poll() is not None:
                        break
                    time.sleep(0.2)
                    continue
                line = line.rstrip()
                with self.lock:
                    self.log.append(line)
                    if "back to the start" in line or "model state went bad" in line:
                        self.stats["resets"] += 1
                        self.event(line.split("]: ")[-1])
                    elif "corridor:" in line or "map errors" in line or "perturbed" in line or "[ERROR]" in line:
                        self.event(line.split("]: ")[-1])
        with self.lock:
            if self.proc is proc:
                self.state = f"exited ({proc.returncode})"
                self.running = None

    def apply_live_when_up(self, proc):
        for node, client in self.params.items():
            while proc.poll() is None and not client.wait_for_services(timeout_sec=0.5):
                pass
        if proc.poll() is None:
            with self.lock:
                live = {k: self.settings[k] for k in ["style", *LIVE]}
            self.set_live(live)

    def set_live(self, changes):
        mppi = self.running and self.running["controller"] == "mppi"
        by_node = {}
        if "style" in changes and mppi:
            style = STYLES.get(changes["style"], STYLES["normal"])
            by_node["mppi_controller_node"] = [Parameter(k, value=float(v)) for k, v in style.items()]
        for k, v in changes.items():
            if k == "style":
                continue
            node, name, kind = LIVE[k]
            if node == "mppi_controller_node" and not mppi:
                continue
            by_node.setdefault(node, []).append(Parameter(name, value=kind(v)))
        for node, ps in by_node.items():
            if self.params[node].services_are_ready():
                self.params[node].set_parameters(ps)

    def event(self, text):
        self.events.appendleft({"t": time.strftime("%H:%M:%S"), "text": text})

    def update(self, changes):
        live = {}
        with self.lock:
            for k, v in changes.items():
                if k == "map":
                    for kind, e in v.items():
                        if kind in self.settings["map"]:
                            self.settings["map"][kind].update(e)
                elif k == "style" and v in STYLES:
                    self.settings["style"] = v
                    self.settings["boundary_margin"] = STYLES[v]["boundary_margin"]
                    self.settings["latency"] = STYLES[v]["latency"]
                    live["style"] = v
                elif k in DEFAULTS:
                    self.settings[k] = v
                    if k in LIVE:
                        live[k] = v
            SAVE.parent.mkdir(parents=True, exist_ok=True)
            SAVE.write_text(json.dumps(self.settings, indent=2))
        if live and self.state == "running":
            self.set_live(live)

    def perturb(self, p):
        m = Perturb()
        for k in ("lateral", "heading", "yaw_rate", "side_speed", "speed"):
            setattr(m, k, float(p.get(k, 0.0)))
        self.perturb_pub.publish(m)

    def reset_car(self):
        if self.reset_cli.service_is_ready():
            self.reset_cli.call_async(Trigger.Request())
            with self.lock:
                self.event("car back to the start")

    def snapshot(self):
        with self.lock:
            s = self.stats
            solve = sorted(s["solve"])
            stale = time.time() - s["last"] > 1.0
            pending = self.running is not None and any(self.running[k] != self.settings[k] for k in RESTART)
            return {
                "settings": self.settings,
                "state": self.state,
                "uptime": time.time() - self.started if self.state == "running" else 0,
                "pending_restart": pending,
                "stats": {
                    "speed": s["speed"],
                    "planned": None if stale else s["planned"],
                    "offset": None if stale else s["offset"],
                    "max_offset": s["max_offset"],
                    "emergency": s["emergency"],
                    "recovering": s["recovering"],
                    "resets": s["resets"],
                    "solve_mean": sum(solve) / len(solve) if solve else None,
                    "solve_p95": solve[int(0.95 * (len(solve) - 1))] if solve else None,
                    "mode": "" if stale else s["mode"],
                },
                "events": list(self.events),
                "log": list(self.log)[-40:],
            }


def serve(orch, port):
    page = (Path(__file__).parent / "index.html").read_bytes()
    options = {"tracks": tracks(), "vehicles": vehicles(), "live": list(LIVE), "map_errors": list(MAP_ERRORS)}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, body, kind="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/":
                self.reply(page, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self.reply(orch.snapshot())
            elif self.path == "/api/options":
                self.reply(options)
            else:
                self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
            if self.path == "/api/settings":
                orch.update(body)
            elif self.path == "/api/start":
                orch.update(body)
                threading.Thread(target=orch.start, daemon=True).start()
            elif self.path == "/api/stop":
                threading.Thread(target=orch.stop, daemon=True).start()
            elif self.path == "/api/reset":
                orch.reset_car()
            elif self.path == "/api/perturb":
                orch.perturb(body)
            else:
                self.send_error(404)
                return
            self.reply({"ok": True})

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"sim orchestrator on http://localhost:{port}", flush=True)
    server.serve_forever()


def main():
    rclpy.init(args=sys.argv)
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument("--port", type=int, default=8090)
    a.add_argument("--start", action="store_true", help="start a run with the saved settings")
    args = a.parse_args(argv)
    orch = Orchestrator()
    ex = MultiThreadedExecutor()
    ex.add_node(orch)
    threading.Thread(target=ex.spin, daemon=True).start()
    if args.start:
        threading.Thread(target=orch.start, daemon=True).start()
    try:
        serve(orch, args.port)
    except KeyboardInterrupt:
        pass
    finally:
        orch.stop()
        rclpy.try_shutdown()
