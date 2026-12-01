# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import glob
from copy import deepcopy
import os
import json
import numpy as np
import argparse


def recover_truncated_json(text):
    """Recover the complete entries of a log that was truncated while being written.

    Only the incomplete tail is discarded.  Returns ``None`` if the text cannot be
    repaired this way.
    """
    marker = text.find('"entries"')
    array_start = text.find("[", marker) if marker != -1 else -1
    if array_start == -1:
        return None

    depth = 0
    in_string = False
    escaped = False
    last_entry_end = None
    for index in range(array_start + 1, len(text)):
        char = text[index]
        if in_string:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                in_string = False
            continue
        if char == '"':
            in_string = True
        elif char in "{[":
            depth += 1
        elif char in "}]":
            if depth == 0:
                break
            depth -= 1
            if depth == 0 and char == "}":
                last_entry_end = index + 1

    if last_entry_end is None:
        return None
    try:
        return json.loads(text[:last_entry_end] + "]}")
    except json.JSONDecodeError:
        return None


def load_log(filename):
    with open(filename) as f:
        text = f.read()
    try:
        return json.loads(text)
    except json.JSONDecodeError as error:
        data = recover_truncated_json(text)
        if data is None:
            raise
        print(
            f"WARNING: {filename} is truncated ({error}), "
            f"recovered {len(data['entries'])} complete entries"
        )
        return data


arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--raw", type=str, required=True)
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--dt", type=float, default=0.005)
args = arg_parser.parse_args()

os.makedirs(args.logdir, exist_ok=True)

for logfile in glob.glob(f"{args.raw}/*.json"):
    try:
        data = load_log(logfile)
    except json.JSONDecodeError as error:
        print(f"WARNING: skipping unreadable log {logfile}: {error}")
        continue
    if len(data["entries"]) < 2:
        print(f"WARNING: skipping {logfile}, it has fewer than two entries")
        continue
    data_output = deepcopy(data)
    data_output["entries"] = []
    data_output["dt"] = args.dt

    duration = data["entries"][-1]["timestamp"]
    print(f"* Processing {logfile} with duration {duration:.2f}s")
    ts = np.arange(0.0, duration, args.dt)
    frame = 0

    for t in ts:
        while (
            frame + 1 < len(data["entries"]) - 1
            and t > data["entries"][frame + 1]["timestamp"]
        ):
            frame += 1
        entry_1 = data["entries"][frame]
        entry_2 = data["entries"][frame + 1]
        new_entry = {}

        for key in entry_1:
            if key == "timestamp":
                continue
            new_entry[key] = entry_1[key] + (entry_2[key] - entry_1[key]) * (
                t - entry_1["timestamp"]
            ) / (entry_2["timestamp"] - entry_1["timestamp"])

        new_entry["torque_enable"] = (
            True if (new_entry["torque_enable"] > 0.5) else False
        )
        new_entry["timestamp"] = t

        data_output["entries"].append(new_entry)

    filename = os.path.basename(logfile)
    output_filename = f"{args.logdir}/{filename}"
    # Write atomically so an interrupted run does not leave a truncated log behind.
    tmp_output_filename = f"{output_filename}.tmp"
    with open(tmp_output_filename, "w") as f:
        json.dump(data_output, f)
    os.replace(tmp_output_filename, output_filename)
