#!/usr/bin/env python3
"""
Parallel version of run_ablation_1d.py: the same 1D sweep over the master config,
with every (setting, density) batch run by run_ablation_parallel.py across N
isolated, lidar-lockstepped Gazebo environments.

Output layout matches run_ablation_1d.py, so the existing analysis reads it as is:
    <outdir>/<Sweep>/<param>_<value>/results_r<density>.json
The baseline setting is run once and its results copied into the other sweeps.

Resumable: a batch whose results file already exists is skipped, so after an
interruption the same command continues where it stopped.

    python3 src/rmf_gz/run_ablation_parallel_sweep.py \
        --config src/rmf_gz/ablation_config.yaml --outdir results_parallel_lockstep --slots 8

Stop it with `pkill -INT -f run_ablation_parallel` (driver, parallel runner and its
slots all shut down cleanly on SIGINT).
"""

import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_ablation_1d import generate_temp_config


def main():
    ap = argparse.ArgumentParser(description="1D ablation sweep over parallel lockstepped environments")
    ap.add_argument("--config", default="src/rmf_gz/ablation_config.yaml", help="master config")
    ap.add_argument("--outdir", default="results_parallel_lockstep")
    ap.add_argument("--slots", type=int, default=8, help="parallel environments")
    ap.add_argument("--rtf", type=float, default=None, help="real-time factor cap (default: from config)")
    ap.add_argument("--only", nargs="+", metavar="RADIUS:DENSITY", default=None,
                    help="run only these (sphere radius, density) batches, e.g. --only 0.1:1.5 0.1:1.75")
    ap.add_argument("--domain-base", type=int, default=None,
                    help="first ROS_DOMAIN_ID of the slots (run_ablation_parallel.py, default 20); give "
                         "concurrent sweeps disjoint ranges, which also separates their worlds and partitions")
    ap.add_argument("--world-type", choices=["2d", "3d"], default=None,
                    help="world generator (run_ablation_parallel.py); default: 2d if the config's "
                         "simulation.world_name is random2d, else 3d")
    args = ap.parse_args()
    only = None if args.only is None else {tuple(float(x) for x in s.split(":")) for s in args.only}

    master_cfg = yaml.safe_load(open(args.config))
    world_type = args.world_type or ("2d" if master_cfg["simulation"].get("world_name") == "random2d" else "3d")
    abl = master_cfg['ablation']
    densities = abl.get('densities', [1.5, 2.0, 3.0])
    radii = abl.get('radii', [0.5])
    num_runs = abl.get('runs_per_density', 3)
    timeout = master_cfg['simulation'].get('run_timeout_s', 100.0)
    if 'controller_script_paths' in abl:
        sys.exit("controller_script_paths (several controller scripts) is not supported, use run_ablation_1d.py")
    ctrl_script = os.path.abspath(os.path.expanduser(abl['controller_script_path']))

    baseline = {
        'controller': master_cfg['controllers'][0],
        'lidar_rate': master_cfg['lidar_rates'][0],
        'noise': master_cfg['lidar_noise_scale'][0],
        'sphere_radius': radii[0],
    }
    sweeps = [
        ("Controller_Ablation",   master_cfg['controllers'],       'controller'),
        ("LidarRate_Ablation",    master_cfg['lidar_rates'],       'lidar_rate'),
        ("Noise_Ablation",        master_cfg['lidar_noise_scale'], 'noise'),
        ("SphereRadius_Ablation", radii,                           'sphere_radius'),
    ]

    outdir = Path(args.outdir).resolve()
    cfg_dir = outdir / "_configs"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy(args.config, outdir / "master_config.yaml")

    # (sweep dir, tag, params); the baseline runs in the first sweep, the others copy it
    batches, baseline_dir, copies = [], None, []
    for sweep, values, key in sweeps:
        for val in values:
            params = dict(baseline, **{key: val})
            tag = f"{key}_{str(val).replace('.', '_')}"
            if params == baseline:
                if baseline_dir is not None:
                    copies.append(outdir / sweep / tag)
                    continue
                baseline_dir = outdir / sweep / tag
            batches.append((outdir / sweep, tag, params))

    n_batches = len(batches) * len(densities)
    print(f"\n{'='*70}\n  PARALLEL 1D SWEEP — {len(batches)} settings x {len(densities)} densities x "
          f"{num_runs} runs = {n_batches * num_runs} runs, {args.slots} slots\n"
          f"  controller {ctrl_script}\n  worlds     {world_type}\n  output     {outdir}\n{'='*70}", flush=True)

    t0, done = time.time(), 0
    try:
        for sweep_dir, tag, params in batches:
            # named after the setting, so run_ablation_parallel writes <sweep_dir>/<tag>/results_r<d>.json
            cfg_path = cfg_dir / sweep_dir.name / f"{tag}.yaml"
            cfg_path.parent.mkdir(exist_ok=True)
            generate_temp_config(master_cfg, params, str(cfg_path))

            for density in densities:
                done += 1
                if only is not None and (float(params['sphere_radius']), float(density)) not in only:
                    continue
                result = sweep_dir / tag / f"results_r{float(density)}.json"
                if result.exists():
                    print(f"\n  [{done}/{n_batches}] {sweep_dir.name}/{tag} density {density}: done already, skipped",
                          flush=True)
                    continue
                print(f"\n  [{done}/{n_batches}] {sweep_dir.name}/{tag} density {density} "
                      f"sphere radius {params['sphere_radius']}  ({(time.time() - t0) / 3600:.1f} h elapsed)",
                      flush=True)
                cmd = [sys.executable, "-u", str(HERE / "run_ablation_parallel.py"),
                       "--configs", str(cfg_path),
                       "--density", str(float(density)),
                       "--sphere-radius", str(params['sphere_radius']),
                       "--runs", str(num_runs),
                       "--slots", str(args.slots),
                       "--timeout", str(timeout),
                       "--controller", ctrl_script,
                       "--outdir", str(sweep_dir)]
                if args.rtf is not None:
                    cmd += ["--rtf", str(args.rtf)]
                if args.domain_base is not None:
                    cmd += ["--domain-base", str(args.domain_base)]
                if world_type != "3d":
                    cmd += ["--world-type", world_type]
                if subprocess.run(cmd).returncode != 0:
                    print(f"  [!] batch failed, continuing with the next one", flush=True)
    except KeyboardInterrupt:
        print("\n  interrupted — rerun the same command to resume", flush=True)
        sys.exit(1)

    for dst in copies:
        dst.mkdir(parents=True, exist_ok=True)
        for f in baseline_dir.glob("*.json"):
            shutil.copy(f, dst / f.name)
        print(f"  baseline results copied to {dst}")

    print(f"\n  ALL BATCHES COMPLETE in {(time.time() - t0) / 3600:.1f} h\n", flush=True)


if __name__ == "__main__":
    main()
