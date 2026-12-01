# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import json
import datetime
import os
import sys
import tempfile
import numpy as np
import argparse
import time
from .dynamixel import DynamixelActuatorV1, DynamixelXL320
from .xseries import DynamixelXSeries, check_registers
from bam.trajectory import *

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--mass", type=float, required=True)
arg_parser.add_argument("--arm-mass", type=float, required=True)
arg_parser.add_argument("--length", type=float, required=True)
arg_parser.add_argument("--port", type=str, default="/dev/ttyUSB0")
arg_parser.add_argument(
    "--id",
    type=int,
    default=1,
    help="servo ID (default 1, the value used by the original protocol)",
)
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--trajectory", type=str, default="lift_and_drop")
arg_parser.add_argument("--motor", type=str, required=True)
arg_parser.add_argument("--kp", type=int, default=32)
arg_parser.add_argument("--vin", type=float, default=None,
                        help="supply voltage used by the fit; required for the X series")
arg_parser.add_argument("--unit", type=str, default=None,
                        help="label of the physical servo; defaults to the --logdir name "
                             "for the X series")
args = arg_parser.parse_args()

if args.trajectory not in trajectories:
    raise ValueError(f"Unknown trajectory: {args.trajectory}")

_XL330_MOTORS = {"xl330", "xl330i"}
_XSERIES_MOTORS = {"xh540", "xm540", "xm430"}

if args.motor.startswith(("xh", "xm")) and args.motor not in _XSERIES_MOTORS:
    arg_parser.error(
        f"unsupported motor name {args.motor!r} for the X series; "
        f"use one of {sorted(_XSERIES_MOTORS)}"
    )

os.makedirs(args.logdir, exist_ok=True)

if args.motor in _XSERIES_MOTORS:
    # The fit reads the supply voltage from this argument, not from the measured channel,
    # so a silent default would bias kt and R. The unit label is what keeps logs from
    # different servos of the same model apart.
    if args.vin is None:
        arg_parser.error("--vin is required for the X series (set it to the supply voltage)")
    if args.unit is None:
        # The protocol names the log directory after the servo, so use that label.
        args.unit = os.path.basename(os.path.normpath(args.logdir)) or args.motor
elif args.vin is None:
    args.vin = 15.0

# XL330-specific conversion helpers
_XL330_RADS_PER_SEC_PER_COUNT = 0.229 * (2.0 * np.pi / 60.0)
_XL330_PWM_LIMIT = 885  # XL330 Present PWM limit (counts)


def convert_xl330_velocity(raw_signed: float) -> float:
    return float(raw_signed) * _XL330_RADS_PER_SEC_PER_COUNT


def convert_xl330_pwm_to_duty(raw: float) -> float:
    x = float(raw)
    if x > 2**15 - 1:
        x -= 2**16
    return np.clip(x / _XL330_PWM_LIMIT, -1.0, 1.0)


trajectory = trajectories[args.trajectory]

# Fail before the arm moves, not after: the log directory must exist and be writable.
try:
    os.makedirs(args.logdir, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=args.logdir):
        pass
except OSError as e:
    raise SystemExit(f"cannot write to --logdir {args.logdir}: {e}")

data = {
    "mass": args.mass,
    "arm-mass": args.arm_mass,
    "length": args.length,
    "kp": args.kp,
    "vin": args.vin,
    "motor": args.motor,
    "id": args.id,
    "trajectory": args.trajectory,
    "entries": [],
}
if args.motor in _XSERIES_MOTORS:
    data["unit"] = args.unit

c = dxl = None  # set once the bus is open; the shutdown below only runs if it is


def write_goal(position):
    if args.motor in _XL330_MOTORS:
        c.write_goal_position(ID, position)
    else:
        dxl.set_goal_position(position)


def write_torque(enable):
    if args.motor in _XL330_MOTORS:
        c.write_torque_enable(ID, enable)
    else:
        dxl.set_torque(enable)


# Initialisation and recording share one protected block: whatever fails from the moment
# the bus is open, the arm is lowered, torque is disabled and the log is saved.
aborted = None
torque_enable = False
try:
    # ── Controller initialisation ────────────────────────────────────────────
    if args.motor in _XL330_MOTORS:
        from rustypot import Xl330PyController

        c = Xl330PyController(args.port, baudrate=1000000, timeout=0.01)
        ID = args.id
    elif args.motor in _XSERIES_MOTORS:
        dxl = DynamixelXSeries(args.port, id=args.id)
    else:
        dxl = DynamixelActuatorV1(args.port, id=args.id)

    start = time.time()
    while time.time() - start < 1.0:
        goal_position, torque_enable = trajectory(0)
        if torque_enable:
            write_goal(goal_position)
        write_torque(torque_enable)
        if args.motor in _XL330_MOTORS:
            c.write_position_p_gain(ID, args.kp)
        else:
            dxl.set_p_gain(args.kp)

    if args.motor in _XSERIES_MOTORS:
        registers = dxl.read_registers()
        register_problems = check_registers(registers)
        for problem in register_problems:
            print(f"WARNING: {problem}")
        data["registers"] = registers
        data["register_problems"] = register_problems

    # ── Recording loop ───────────────────────────────────────────────────────
    start = time.time()
    while time.time() - start < trajectory.duration:
        t = time.time() - start
        goal_position, new_torque_enable = trajectory(t)
        if new_torque_enable != torque_enable:
            write_torque(new_torque_enable)
            torque_enable = new_torque_enable
            time.sleep(0.001)
        if torque_enable:
            write_goal(goal_position)
            time.sleep(0.001)

        t0 = time.time() - start

        if args.motor in _XL330_MOTORS:
            entry = {}
            entry["position"] = c.read_present_position(ID)[0]
            entry["speed"] = convert_xl330_velocity(c.read_present_velocity(ID)[0])
            entry["load"] = convert_xl330_pwm_to_duty(c.read_present_pwm(ID)[0])
            entry["input_volts"] = c.read_present_input_voltage(ID)[0] / 10.0
            entry["temp"] = c.read_present_temperature(ID)[0]
        else:
            entry = dxl.read_data()

        t1 = time.time() - start

        entry["timestamp"] = (t0 + t1) / 2.0
        entry["goal_position"] = goal_position
        entry["torque_enable"] = torque_enable
        data["entries"].append(entry)
except BaseException as e:  # communication error, Ctrl-C, ...
    aborted = e
    data["aborted"] = f"{type(e).__name__}: {e}"
    print(f"ERROR: recording aborted after {len(data['entries'])} samples: "
          f"{data['aborted']}", file=sys.stderr)

# ── Return to zero, then release ─────────────────────────────────────────────
# Lower the arm under position control before disabling torque, so a loaded arm is not
# dropped. Each step is attempted even if the previous one failed, and every failure is
# recorded: a servo left powered must not look like a clean run.
shutdown_errors = []
if c is not None or dxl is not None:
    try:
        goal_position = data["entries"][-1]["position"] if data["entries"] else 0.0
        return_dt = 0.01
        max_variation = return_dt * 1.0
        while abs(goal_position) > 0:
            if goal_position > 0:
                goal_position = max(0, goal_position - max_variation)
            else:
                goal_position = min(0, goal_position + max_variation)
            write_goal(goal_position)
            time.sleep(return_dt)
    except BaseException as e:
        shutdown_errors.append(f"return to zero: {type(e).__name__}: {e}")
    try:
        write_torque(False)
    except BaseException as e:
        shutdown_errors.append(f"disable torque: {type(e).__name__}: {e}")
for error in shutdown_errors:
    print(f"ERROR: {error}", file=sys.stderr)
if shutdown_errors:
    data["shutdown_errors"] = shutdown_errors
    print("ERROR: the servo may still be powered; disable torque or cut the supply "
          "before touching the arm", file=sys.stderr)

# ── Save ─────────────────────────────────────────────────────────────────────
# A log is always kept. An aborted one is named so that it stays out of a normal fit
# directory; a complete log whose shutdown failed keeps its normal name (the data are
# good) but carries shutdown_errors, and the exit code is non-zero either way.
date = datetime.datetime.now().strftime("%Y-%m-%d_%Hh%Mm%S")
suffix = "_aborted" if aborted is not None else ""
filename = f"{args.logdir}/{date}{suffix}.json"
with open(filename, "w") as f:
    json.dump(data, f)
print(f"saved {filename} ({len(data['entries'])} samples)")

if aborted is not None:
    sys.exit(1)
if shutdown_errors:
    sys.exit(2)

if args.motor in _XSERIES_MOTORS:
    measured = float(np.median([entry["input_volts"] for entry in data["entries"]]))
    if abs(measured - args.vin) > 0.3:
        print(f"WARNING: --vin {args.vin} V but the servo measured {measured:.1f} V "
              "(median); the fit will use --vin")
