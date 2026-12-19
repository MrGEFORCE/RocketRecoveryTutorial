"""Non-blocking kRPC stream recorder for the last 2 km of recovery."""

import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from queue import Full, Queue
import sys
from threading import Thread
import time

from . import attitude, terminal

LOG_DIR = Path(__file__).resolve().parents[1] / "logs" / "recovery"
START_AGL = 2000.
AXES = ("up", "north", "east")


def warn(message):
    print(f"\n[telemetry] {message}", file=sys.stderr, flush=True)


class Recorder:
    """Only read cached values in the kRPC callback. Never issue RPCs there."""

    def __init__(self, conn, vessel, directory=LOG_DIR, *, correct=True):
        self.conn = conn
        self.vessel = vessel
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        self.path = Path(directory) / f"recovery_{stamp}.csv"
        self.queue = Queue(maxsize=4096)
        self.worker = Thread(target=self._write, name="recovery-log", daemon=True)
        self.streams = {}
        self.columns = ["wall_s"]
        self.command = {}
        self.active = False
        self.failed = False
        self.last_ut = None
        self.started = time.perf_counter()
        self.meta = dict(schema=1, utc=stamp, start_agl_m=START_AGL, correction_enabled=correct,
                         guidance={k: v for k, v in vars(terminal).items() if k.isupper()}, samples=0, dropped=0,
                         unavailable={}, missing={}, outcome="recording")
        self.meta["attitude"] = {key: getattr(attitude, key).tolist() for key in (
            "ANGLE_GAIN", "RATE_GAIN", "RATE_LIMIT", "TERMINAL_ANGLE_GAIN",
            "TERMINAL_RATE_GAIN", "TERMINAL_RATE_LIMIT")}
        self.meta["attitude"].update(ROLL_KI=attitude.ROLL_KI, ROLL_TRIM_LIMIT=attitude.ROLL_TRIM_LIMIT)

    def _subscribe(self, names, func, *args):
        self.columns.extend(names)
        try:
            stream = self.conn.add_stream(func, *args)
            stream.start(wait=False)
            self.streams[names] = stream
        except Exception as exc:
            self.meta["unavailable"][names[0]] = str(exc)

    def __enter__(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            v = self.vessel
            body = v.orbit.body
            flight = v.flight(body.reference_frame)
            local = v.flight(v.surface_reference_frame)
            self.meta.update(vessel=v.name, body=body.name, radius_m=body.equatorial_radius,
                             gravity_mps2=body.surface_gravity, dry_mass_kg=v.dry_mass)
            for obj, fields in (
                (self.conn.space_center, {"ut_s": "ut"}),
                (flight, {"agl_m": "surface_altitude", "asl_m": "mean_altitude",
                          "vertical_mps": "vertical_speed", "horizontal_mps": "horizontal_speed",
                          "lat_deg": "latitude", "lon_deg": "longitude",
                          "density_kg_m3": "atmosphere_density", "q_pa": "dynamic_pressure",
                          "pressure_pa": "static_pressure", "mach": "mach",
                          "aoa_deg": "angle_of_attack", "sideslip_deg": "sideslip_angle"}),
                (v, {"mass_kg": "mass", "thrust_n": "thrust", "available_n": "available_thrust",
                     "isp_s": "specific_impulse", "situation": "situation"}),
                (v.control, {"throttle_read": "throttle", "gear": "gear"}),
            ):
                for column, attr in fields.items():
                    self._subscribe((column,), getattr, obj, attr)
            for field, prefix in (("aerodynamic_force", "aero"), ("drag", "drag"), ("lift", "lift")):
                self._subscribe(tuple(f"{prefix}_{a}_n" for a in AXES), getattr, local, field)
            self._subscribe(tuple(f"nose_{a}" for a in AXES), getattr, local, "direction")
            self._subscribe(tuple(f"quat_{a}" for a in "xyzw"), getattr, local, "rotation")
            self._subscribe(tuple(f"omega_{a}_rad_s" for a in AXES), v.angular_velocity,
                            v.surface_reference_frame)
            for propellant in ("LiquidFuel", "Oxidizer"):
                self._subscribe((propellant + "_units",), v.resources.amount, propellant)
            if ("ut_s",) not in self.streams or ("agl_m",) not in self.streams:
                raise RuntimeError("UT or AGL stream unavailable")
            if self.meta["unavailable"]:
                warn("unavailable streams: " + ", ".join(self.meta["unavailable"]))
            self._save_meta()
            self.worker.start()
            self.conn.add_stream_update_callback(self._sample)
            self.active = True
            print(f"Recovery log armed at {START_AGL:.0f} m AGL: {self.path}")
        except Exception as exc:
            warn(f"logging disabled: {exc}")
        return self

    def set_command(self, stage, throttle, pid, floor, direction, command, error, trim, weight,
                    velocity, dt):
        # Replace the entire snapshot so a sample never observes a partial command.
        try:
            cmd_ut = self.streams[("ut_s",)]()
        except Exception:
            cmd_ut = None
        self.command = dict(
            cmd_ut_s=cmd_ut,
            cmd_wall_s=time.perf_counter() - self.started, control_dt_s=dt, stage=stage,
            throttle_cmd=throttle, pid_cmd=pid, guard_floor=floor, roll_trim=trim,
            terminal_weight=weight, pitch_cmd=command[0], roll_cmd=command[1], yaw_cmd=command[2],
            pitch_err_rad=error[0], roll_err_rad=error[1], yaw_err_rad=error[2],
            target_up=direction[0], target_north=direction[1], target_east=direction[2],
            v_up_mps=velocity[0], v_north_mps=velocity[1], v_east_mps=velocity[2])

    def _sample(self):
        if self.failed:
            return
        try:
            ut = self.streams[("ut_s",)]()
            agl = self.streams[("agl_m",)]()
            if not math.isfinite(ut) or not math.isfinite(agl) or agl > START_AGL or ut == self.last_ut:
                return
            row = dict(ut_s=ut, agl_m=agl, wall_s=time.perf_counter() - self.started)
            for names, stream in self.streams.items():
                if names[0] in row:
                    continue
                try:
                    value = stream()
                    if names == ("situation",):
                        value = value.name
                    if value is None:
                        raise ValueError("no data")
                    row.update(zip(names, (value,) if len(names) == 1 else value, strict=True))
                except Exception:
                    missing = self.meta["missing"]
                    missing[names[0]] = missing.get(names[0], 0) + 1
            row.update(self.command)
            self.queue.put_nowait(row)
            self.last_ut = ut
        except Full:
            self.meta["dropped"] += 1
        except Exception as exc:
            # A destroyed vessel can invalidate the altitude stream first.
            self.meta["last_stream_error"] = str(exc)

    def checkpoint(self):
        try:
            self._save_meta()
        except Exception as exc:
            warn(f"metadata checkpoint failed: {exc}")

    def _save_meta(self):
        path = self.path.with_suffix(".json")
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps(self.meta, indent=2, ensure_ascii=False), encoding="utf-8")
        temp.replace(path)

    def _write(self):
        try:
            with self.path.open("x", newline="", encoding="utf-8") as out:
                columns = self.columns.copy()
                columns += ("cmd_ut_s cmd_wall_s control_dt_s stage throttle_cmd pid_cmd guard_floor "
                            "roll_trim terminal_weight pitch_cmd roll_cmd yaw_cmd pitch_err_rad "
                            "roll_err_rad yaw_err_rad target_up target_north target_east "
                            "v_up_mps v_north_mps v_east_mps").split()
                writer = csv.DictWriter(out, fieldnames=columns)
                writer.writeheader()
                out.flush()
                while True:
                    row = self.queue.get()
                    if row is None:
                        break
                    writer.writerow(row)
                    out.flush()
                    self.meta["samples"] += 1
                    self.meta.setdefault("first_ut_s", row["ut_s"])
                    self.meta["last_ut_s"] = row["ut_s"]
        except Exception as exc:
            self.failed = True
            warn(f"write failed: {exc}")

    def __exit__(self, kind, exc, traceback):
        try:
            if self.active:
                try:
                    self.conn.remove_stream_update_callback(self._sample)
                except Exception as error:
                    warn(f"stream callback removal failed: {error}")
            if self.worker.is_alive():
                self.queue.put(None, timeout=1)
                self.worker.join(timeout=3)
            if self.worker.is_alive():
                warn("writer still busy, log may be incomplete")
            elif self.path.exists() and not self.failed:
                self.meta["outcome"] = kind.__name__ if kind else self.meta.get("result", "stopped")
                if exc is not None:
                    self.meta["exception"] = str(exc)
                self._save_meta()
                print(f"Recovery log: {self.meta['samples']} samples, "
                      f"{self.meta['dropped']} dropped | {self.path}")
        except Exception as error:
            warn(f"log close failed: {error}")
        # The recovery entry point closes its dedicated connection immediately afterwards.
