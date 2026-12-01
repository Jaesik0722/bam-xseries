# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import argparse
import os
import subprocess
import sys
import time


arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--mass", type=float, required=True)
arg_parser.add_argument("--arm-mass", type=float, required=True)
arg_parser.add_argument("--length", type=float, required=True)
arg_parser.add_argument("--motor", type=str, required=True)
arg_parser.add_argument("--port", type=str, default="/dev/ttyUSB0")
arg_parser.add_argument(
    "--id",
    type=int,
    default=1,
    help="servo ID (X-series recorders support any ID; default 1)",
)
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--vin", type=float, required=False, default=None)
arg_parser.add_argument(
    "--unit", type=str, default=None,
    help="label of the servo; defaults to the name of the --logdir directory",
)
arg_parser.add_argument("--kp", type=int, nargs="+", default=None,
                        help="override the P gain list, e.g. --kp 100 200 400 or --kp 800; "
                             "the X series defaults to 100, 200 and 400")
arg_parser.add_argument("--speak", action="store_true")
args = arg_parser.parse_args()

KPS = {
    "mx64": [4, 8, 16, 32],
    "mx106": [4, 8, 16, 32],
    "xl320": [4, 8, 16, 32],
    "xl330": [50, 100, 200, 300, 400],
    "xl330i": [50, 100, 200, 300, 400],
    # DYNAMIXEL X series, per PROTOCOL.md section 4.3
    "xh540": [100, 200, 400, 800],
    "xm540": [100, 200, 400, 800],
    "xm430": [100, 200, 400, 800],
}
XSERIES = {"xh540", "xm540", "xm430"}
# Default sweep for the X series. kp 800 is still available with --kp 800, but it is left
# out of the default: the 150 mm arm failed a loaded steps run at that gain.
XSERIES_DEFAULT_KPS = (100, 200, 400, 800)

if args.motor not in KPS:
    raise ValueError(f"Unknown motor '{args.motor}'. Known motors: {list(KPS.keys())}")

kps = args.kp if args.kp is not None else (
    XSERIES_DEFAULT_KPS if args.motor in XSERIES else KPS[args.motor]
)
if args.motor in XSERIES:
    if args.vin is None:
        arg_parser.error("--vin is required for the X series")
    if args.unit is None:
        # The protocol names the log directory after the servo, so the directory name is
        # the unit label unless one is given explicitly.
        args.unit = os.path.basename(os.path.normpath(args.logdir)) or args.motor
    # PROTOCOL.md section 5.1: all seven trajectories
    trajectories = ["sin_time_square", "sin_sin", "lift_and_drop", "up_and_down",
                    "half_sine", "steps", "nothing"]
else:
    if args.vin is None:
        args.vin = 15.0
    trajectories = ["sin_sin", "lift_and_drop", "up_and_down", "sin_time_square"]

# The recorder runs in the interpreter running this script, so it uses the same installed
# package whether that came from pip or uv.
command_base = [
    sys.executable, "-m", "bam.dynamixel.record",
    "--mass", str(args.mass), "--arm-mass", str(args.arm_mass), "--length", str(args.length),
    "--port", args.port, "--id", str(args.id), "--logdir", args.logdir,
    "--motor", args.motor, "--vin", str(args.vin),
]
if args.unit is not None:
    command_base += ["--unit", args.unit]


for kp in kps:
    for trajectory in trajectories:
        sentence = f"Kp {kp}, trajectory {trajectory.replace('_', ' ')}"
        print(sentence)

        if args.speak:
            from gtts import gTTS

            myobj = gTTS(text=sentence, lang="en", slow=False)
            myobj.save("/tmp/message.mp3")
            os.system("mpg321 /tmp/message.mp3")

        command = command_base + ["--kp", str(kp), "--trajectory", trajectory]
        result = subprocess.run(command)
        if result.returncode != 0:
            # Stop rather than run the rest of the grid against a fault (bus error, wrong
            # port, servo in hardware error). Logs already saved are kept.
            sys.exit(f"stopped: kp {kp}, {trajectory} failed with exit code "
                     f"{result.returncode}; fix the cause and record the remaining cells")

        if trajectory == "sin_time_square":
            time.sleep(3)
