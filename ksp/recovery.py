"""Run with python -m ksp.recovery after selecting the booster."""

import argparse
from contextlib import nullcontext
import shutil
import time

import krpc
import numpy as np

from krpc.services.spacecenter import VesselSituation
from scipy.spatial.transform import Rotation

from .kerbin import KerbinCorrection, MIN_HEIGHT, WEST
from . import terminal
from .attitude import AttitudeController, NOSE, target_direction
from .common import set_engine_gimbal
from .telemetry import Recorder, LOG_DIR


FINAL_AGL = terminal.GATE
CUTOFF_AGL = 14.
CUTOFF_SPEED = 5.
GEAR_AGL = 250.


class Status:
    def __init__(self):
        self.next_update = 0
        self.width = 0

    def update(self, stage, altitude, throttle, error, rate, command, trim=0., info=""):
        now = time.perf_counter()
        if now < self.next_update:
            return
        self.next_update = now + 0.2
        pitch, roll, yaw = np.degrees(error)
        text = (f"{stage} {altitude:6.0f}m {info}| R {roll:+6.1f}deg "
                f"{np.degrees(rate[1]):+5.1f}/s u={command[1]:+.2f} I={trim:+.3f} "
                f"P {pitch:+6.1f} Y {yaw:+6.1f} | T {throttle:.0%}")
        limit = max(1, shutil.get_terminal_size().columns - 1)
        line = text[:limit]
        print("\r" + line.ljust(min(limit, self.width)), end="", flush=True)
        self.width = len(line)

    def finish(self):
        if self.width:
            print(flush=True)
            self.width = 0


def recover(space_center, vessel, *, correct=True, log=None):
    body = vessel.orbit.body.reference_frame
    surface = vessel.surface_reference_frame
    flight = vessel.flight(body)
    control = vessel.control
    attitude = AttitudeController()
    extended_gimbal = False
    correction = KerbinCorrection()
    if not correct:
        correction.stop("disabled")
    if log is not None:
        log.meta["correction"] = correction.report
    result = "Control released."
    status = Status()
    engines = []
    stack = [vessel.parts.root]
    while stack:
        part = stack.pop()
        if part.title == "S3 KS-25“矢量”液体燃料引擎" or part.name == "SSME":
            engines.append(part)
        stack.extend(part.children)

    vessel.auto_pilot.disengage()
    control.sas = False
    control.rcs = True
    control.gear = False
    control.set_action_group(8, True)
    set_engine_gimbal(engines, 0.2)
    if log is not None:
        log.meta["gimbal_engines"] = len(engines)
    if not engines:
        print("Warning: no KS-25 engines matched. Terminal gimbal control unavailable.")
    print("Quaternion recovery started | P/R/Y = body errors (deg), u = roll input, I = roll trim")
    final = False
    gravity = vessel.orbit.body.surface_gravity
    guard = False
    reported = not correct
    gear = False
    last_attitude = time.perf_counter()
    try:
        while True:
            altitude = flight.surface_altitude
            if not final:
                mean_altitude = flight.mean_altitude
            if not final and altitude <= FINAL_AGL:
                final = True

            if final:
                descent = -flight.vertical_speed
                if vessel.situation in (VesselSituation.landed, VesselSituation.splashed):
                    result = f"{vessel.situation.name} at {flight.longitude:.5f} deg"
                    break
                if altitude <= CUTOFF_AGL and descent <= CUTOFF_SPEED:
                    result = f"Low-speed cutoff: {descent:.1f} m/s down at {flight.longitude:.5f} deg"
                    break

            # The surface frame moves with the ship. Measure velocity against
            # the rotating planet first, then rotate the vector without translation.
            velocity = space_center.transform_direction(flight.velocity, body, surface)
            rotation = vessel.rotation(surface)
            nose = Rotation.from_quat(rotation).apply(NOSE)
            burn = None
            info = ""
            if not correction.done:
                if final or (mean_altitude < MIN_HEIGHT and correction.started is None):
                    correction.stop("altitude_limit")
                else:
                    ut = space_center.ut
                    burn = correction.step(vessel, flight, mean_altitude, velocity, nose, ut)
            if correction.done and not reported:
                reported = True
                control.throttle = 0.
                status.finish()
                if log is not None and log.active:
                    log.checkpoint()
                reason = correction.report["reason"]
                if correction.started is None:
                    print(f"Westward correction skipped: {reason}")
                else:
                    print(f"Correction ended ({reason}) after {correction.report['duration_s']:.2f}s, "
                          f"estimated east error {correction.remaining / 1000:+.2f} km, "
                          f"burn delta-v {correction.used:.1f} m/s, pauses={correction.report['pauses']}")
            if final and not extended_gimbal and altitude <= terminal.GIMBAL_HEIGHT:
                set_engine_gimbal(engines, terminal.GIMBAL)
                extended_gimbal = True
            direction = WEST if burn is not None else target_direction(velocity, final, altitude, nose)
            omega = vessel.angular_velocity(surface)
            sampled = time.perf_counter()
            control_dt = sampled - last_attitude
            command, error, rate = attitude.update(
                rotation, omega, direction, control_dt,
                final_altitude=altitude if final else None,
            )
            last_attitude = sampled
            control.pitch, control.roll, control.yaw = map(float, command)

            if final:
                available = vessel.available_thrust
                vertical = available * nose[0] / vessel.mass
                pid = float(terminal.speed_throttle(altitude, descent, vertical, gravity))
                floor = float(terminal.reserve(altitude, descent, vertical, gravity))
                throttle = float(min(terminal.throttle_limit(altitude), max(pid, floor)))
                guard = floor > pid
                horizontal = np.linalg.norm(velocity[1:])
                tilt = np.degrees(np.arccos(np.clip(nose[0], -1., 1.)))
                info = f"down={descent:.1f} H={horizontal:.2f} tilt={tilt:.1f} T={throttle:.0%} "
                if not gear and altitude < GEAR_AGL:
                    control.gear = True
                    gear = True
            elif burn is not None:
                throttle = burn
                if correction.remaining is not None:
                    info = f"{ut - correction.started:.1f}s east={correction.remaining / 1000:+.2f}km T={burn:.0%} "
            else:
                throttle = 0.33 if mean_altitude < 26000 and np.linalg.norm(velocity) > 1300 else 0.
            control.throttle = throttle
            stage = "FINAL" if final else "ENTRY"
            if attitude.terminal_weight > 0:
                stage = f"F{attitude.terminal_weight:.0%}"
            if burn is not None:
                stage = "BRAKE" if burn else ("REALIGN" if correction.paused else "ALIGN")
            elif guard:
                stage = "GUARD"
            if log is not None and log.active:
                log.set_command(stage, throttle, pid if final else None, floor if final else None,
                                direction, command, error, attitude.roll_trim, attitude.terminal_weight,
                                velocity, control_dt)
            status.update(stage, altitude, throttle, error, rate, command, attitude.roll_trim, info)
            time.sleep(0.01 if final else 0.05)
    finally:
        status.finish()
        control.throttle = 0.
        control.pitch = control.roll = control.yaw = 0.
        control.rcs = False
    print(result)
    return result


def main(*, correct=True, log_dir=LOG_DIR):
    conn = krpc.connect(name="recovery", address="127.0.0.1", rpc_port=50000, stream_port=50001)
    try:
        vessel = conn.space_center.active_vessel
        recorder = Recorder(conn, vessel, log_dir, correct=correct) if log_dir else nullcontext()
        if log_dir:
            recorder.meta["terminal"] = dict(profile="speed_v2", cutoff_agl_m=CUTOFF_AGL,
                                              cutoff_speed_mps=CUTOFF_SPEED, final_agl_m=FINAL_AGL,
                                              gear_agl_m=GEAR_AGL)
        with recorder as log:
            result = recover(conn.space_center, vessel, correct=correct, log=log)
            if log is not None:
                log.meta["result"] = result
    finally:
        conn.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-correction", action="store_true", help="Skip the saved-scenario longitude burn")
    parser.add_argument("--no-log", action="store_true", help="Disable last-2-km telemetry")
    args = parser.parse_args()
    main(correct=not args.no_correction, log_dir=None if args.no_log else LOG_DIR)
