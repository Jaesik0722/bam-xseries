# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import argparse
import os
import socket
from datetime import datetime
import sys
from multiprocessing import Process
import numpy as np
import json
from copy import deepcopy
import json
import time
import optuna
import wandb

from .logs import Logs
from .model import models, Model, load_model
from . import message
from . import simulate
from .actuators import actuators

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--output", type=str, default="params.json")
arg_parser.add_argument("--method", type=str, default="cmaes")
arg_parser.add_argument("--actuator", type=str, required=True)
arg_parser.add_argument("--model", type=str, required=True)
arg_parser.add_argument("--trials", type=int, default=100_000)
arg_parser.add_argument("--workers", type=int, default=1)
arg_parser.add_argument("--load-study", type=str, default=None)
arg_parser.add_argument("--reset_period", default=None, type=float)
arg_parser.add_argument("--wandb", action="store_true")
arg_parser.add_argument("--set", type=str, default="")
arg_parser.add_argument("--validation_kp", type=int, default=0)
arg_parser.add_argument(
    "--only_kp",
    type=int,
    default=0,
    help="fit only the logs recorded at this P gain (checks kt and R for drift across gains)",
)
arg_parser.add_argument("--eval", action="store_true")
args = arg_parser.parse_args()

# Json params file
params_json_filename = args.output
if not params_json_filename.endswith(".json"):
    params_json_filename = f"output/params_{params_json_filename}.json"
if not args.eval:
    # Fail now rather than after the study if the output cannot be written.
    os.makedirs(os.path.dirname(os.path.abspath(params_json_filename)), exist_ok=True)
    json.dump({}, open(params_json_filename, "w"))

logs = Logs(args.logdir)
if args.only_kp > 0:
    if args.validation_kp > 0:
        raise ValueError("--only_kp and --validation_kp cannot be combined")
    logs = logs.split(args.only_kp)
    print(f"{len(logs.logs)} logs kept at kp = {args.only_kp}")
    if len(logs.logs) == 0:
        raise ValueError(f"No logs at kp = {args.only_kp}")
if not args.eval and args.validation_kp > 0:
    validation_logs = logs.split(args.validation_kp)
    if len(validation_logs.logs) == 0:
        available = sorted({log["kp"] for log in logs.logs})
        raise ValueError(
            f"No logs with kp={args.validation_kp} for validation. "
            f"Available kp values: {available}. Record that P gain or omit "
            "--validation_kp."
        )
    validation_batch = validation_logs.make_batch()
    print(f"{len(validation_logs.logs)} logs splitted for validation")
logs_batch = logs.make_batch()


def compute_score(model: Model, log: dict) -> float:
    simulator = simulate.Simulator(model)
    result = simulator.rollout_log(
        log, reset_period=args.reset_period, simulate_control=True
    )
    positions = np.array(result[0])
    log_positions = np.array([entry["position"] for entry in log["entries"]])

    return np.mean(np.abs(positions - log_positions))


def compute_scores(model: Model, compute_logs=None):
    scores = 0
    for log in compute_logs.logs:
        # t0 = time.time()
        scores += compute_score(model, log)
        # t1 = time.time()
        # elapsed = t1 - t0
        # print(f"Durations: {elapsed:.6f} s")

    return scores / len(compute_logs.logs)


def make_model() -> Model:
    model = models[args.model]()
    model.set_actuator(actuators[args.actuator]())

    if args.set != "":
        parameters = model.get_parameters()
        values = eval(args.set)
        for key in values:
            parameters[key].value = values[key]
            parameters[key].optimize = False

    return model


def objective(trial):
    model = make_model()

    parameters = model.get_parameters()
    for name in parameters:
        parameter = parameters[name]
        if parameter.optimize:
            parameter.value = trial.suggest_float(name, parameter.min, parameter.max)

    return compute_score(model, logs_batch)


last_log = time.time()
last_params_sync = time.time()
wandb_run = None


def sync_params_to_files():
    """Copy the current best params into the run's Files tab as params.json.

    Writes params.json into the run directory (same path each time, so the Files
    tab shows a single file that is updated in place, no version history) and
    uploads it immediately with ``policy="now"``. ``now`` is used rather than a
    ``live`` watcher because the file is (re)created after ``wandb.init`` and a
    live glob registered at init does not reliably pick that up.
    """
    if wandb_run is None:
        return
    dst = os.path.join(wandb_run.dir, "params.json")
    with open(params_json_filename) as src:
        content = src.read()
    with open(dst, "w") as out:
        out.write(content)
    wandb.save(dst, base_path=wandb_run.dir, policy="now")


def save_best(study) -> dict:
    """Write the study's best parameters (plus fixed ones) to the output JSON."""
    data = deepcopy(study.best_params)
    model = make_model()
    for key, parameter in model.get_parameters().items():
        if key not in data:
            data[key] = parameter.value
    data["model"] = args.model
    data["actuator"] = args.actuator
    with open(params_json_filename, "w") as f:
        json.dump(data, f)
    return data


def monitor(study, trial):
    global last_log, last_params_sync, wandb_run
    elapsed = time.time() - last_log

    if args.wandb and wandb_run is None:
        wandb_run = wandb.init(
            name=f"{args.output}_{args.model}_{args.logdir}",
            # Set the project where this run will be logged
            project=f"{args.actuator}_identification",
            # Track hyperparameters and run metadata
            config={
                "logdir": args.logdir,
                "model": args.model,
                "hostname": socket.gethostname(),
            },
        )
    if elapsed > 0.2:
        last_log = time.time()
        trial_number = trial.number
        best_value = study.best_value
        wandb_log = {
            "optim/best_value": best_value,
            "optim/trial_number": trial_number,
        }

        data = save_best(study)
        model_parameters = make_model().get_parameters()

        if args.validation_kp > 0:
            val_model = load_model(params_json_filename)
            val_best_value = compute_score(val_model, validation_batch)
            wandb_log["optim/val_best_value"] = val_best_value

        print()
        message.bright(f"[Trial {trial_number}, Best score: {best_value}]")
        if args.validation_kp > 0:
            message.bright(
                f"[Validation score (kp = {args.validation_kp}): {val_best_value}]"
            )
        print(
            message.emphasis(f"Best params found (saved to {params_json_filename}): ")
        )
        for key in data:
            infos, warning = None, None

            if key in model_parameters:
                if model_parameters[key].optimize:
                    infos = f"min: {model_parameters[key].min}, max: {model_parameters[key].max}"
                else:
                    warning = "not optimized"

            message.print_parameter(key, data[key], infos, warning)

            if type(data[key]) == float:
                wandb_log[f"params/{key}"] = data[key]

        if wandb_run is not None:
            wandb.log(wandb_log)

            # Refresh the Files-tab params.json at most ~once a minute.
            if time.time() - last_params_sync > 60:
                last_params_sync = time.time()
                sync_params_to_files()
    sys.stdout.flush()


if args.eval:
    model = load_model(params_json_filename)
    print(f"Score: {compute_scores(model, logs)}")
else:
    study_name = f"study_{datetime.now().strftime('%Y%m%d_%H%M%S')}"

    # Study URL (when multiple workers are used)
    study_url = f"sqlite:///study.db"
    # study_url = f"mysql://root:root@127.0.0.1:6033/optuna"

    if args.method == "cmaes":
        sampler = optuna.samplers.CmaEsSampler(
            # x0=model.get_parameter_values(),
            restart_strategy="bipop"
        )
    elif args.method == "random":
        sampler = optuna.samplers.RandomSampler()
    elif args.method == "nsgaii":
        sampler = optuna.samplers.NSGAIISampler()
    else:
        raise ValueError(f"Unknown method: {args.method}")

    def optuna_run(enable_monitoring=True):
        if args.workers > 1:
            study = optuna.load_study(
                study_name=study_name, storage=study_url, sampler=sampler
            )
        else:
            study = optuna.create_study(sampler=sampler)
        optuna.logging.set_verbosity(optuna.logging.WARNING)
        callbacks = []
        if enable_monitoring:
            callbacks = [monitor]
        study.optimize(objective, n_trials=args.trials, n_jobs=1, callbacks=callbacks)
        return study

    if args.workers > 1:
        optuna.create_study(study_name=study_name, storage=study_url, sampler=sampler)

    # Running the other workers
    workers = []
    for k in range(args.workers - 1):
        p = Process(target=optuna_run, args=(False,))
        p.start()
        workers.append(p)

    study = optuna_run(True)

    # The other workers write to the same storage; wait for them, then read the study
    # back so that the best trial of any worker is the one saved.
    for p in workers:
        p.join()
    failed = [p.exitcode for p in workers if p.exitcode != 0]
    if failed:
        print(message.yellow(f"WARNING: {len(failed)} worker(s) exited with {failed}"))
    if args.workers > 1:
        study = optuna.load_study(study_name=study_name, storage=study_url)

    # The monitor saves at most every 0.2 s, so the last improvement may not be on disk.
    # Save the final best unconditionally and report its scores.
    save_best(study)
    print()
    message.bright(f"[Final: {len(study.trials)} trials, best score: {study.best_value}]")
    if args.validation_kp > 0:
        final_validation = compute_score(load_model(params_json_filename), validation_batch)
        message.bright(
            f"[Final validation score (kp = {args.validation_kp}): {final_validation}]")
    print(f"Saved to {params_json_filename}")

    # Final flush: make sure the last best params reach the Files tab.
    if args.wandb and wandb_run is not None:
        sync_params_to_files()
        wandb.finish()
