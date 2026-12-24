#!/usr/bin/env python3
"""
Parallel ablation runner — N isolated Gazebo environments at once.

The sequential path (run_ablation_1d.py -> run_experiment.py -> sim_runner.py) is
untouched; this is an alternative driver that reuses sim_runner.run_single() and
run_experiment's result format, so the JSONs it writes are drop-in compatible with
the existing analysis.

Isolation, one slot at a time:
  * ROS_DOMAIN_ID   — separate DDS domain per slot. This is not a namespace trick:
                      the domain selects different discovery/data ports and a
                      separate shared-memory segment, so /clock and /rmf/odom in
                      slot 0 are invisible to slot 1. Linux-safe range is 0-101.
                      It is exported in the PARENT of the worker, because
                      sim_runner hosts its RunMonitor node in-process and reads
                      the domain at rclpy.init() time.
  * GZ_PARTITION    — Gazebo transport does not go through DDS at all; without a
                      partition two gz servers still see each other's topics.
  * RMF_LIDAR_LOCKSTEP=1 — enables the LidarLockstep Gazebo system (src/LidarLockstep.cc)
                      and the scan acknowledgements of the controller: each simulation
                      is held until the controller has the latest LiDAR scan, so the
                      sensing delay no longer depends on how many slots share the
                      machine. --no-lockstep runs the free-running scheme of the
                      sequential drivers instead.
  * SIM_RUNNER_NO_GLOBAL_SWEEP — disables sim_runner's name-based `pkill` fallback,
                      which would otherwise kill the other slots' processes. The
                      per-run process-group teardown (killpg) handles cleanup and
                      is scoped correctly.

World handling: a pool of distinct worlds is generated ONCE, up front (in parallel,
each under its own name via rand_poisson3d.py --name), and every setting replays the
same pool — run k of setting A and run k of setting B see
the identical environment. That is a paired comparison, which removes
world-to-world variance from the setting-to-setting differences.

Note the worlds are written into the INSTALL share dir, because the launch file
sets GZ_SIM_RESOURCE_PATH to $(find-pkg-share rmf_gz)/resources/ — worlds written
only into src/ are never loaded.

    python3 run_ablation_parallel.py \
        --configs src/rmf_gz/cfg_p0.5_8.0.yaml src/rmf_gz/cfg_p2.0_2.0.yaml \
        --density 2.0 --runs 10 --slots 8 --outdir results_parallel
"""

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
WS = HERE.parent.parent                      # /home/arl/lmf_ws
SRC_RES = HERE / "resources"
INSTALL_RES = WS / "install/rmf_gz/share/rmf_gz/resources"
# world generator per world type: "3d" spheres in a box (the ablation), "2d" floor-to-ceiling pillars
# (the 2D benchmark, neural_method_ablation_2d); both take -r, -sr, --name and --world_dir
WORLD_GENS = {"3d": HERE / "scripts/rand_poisson3d.py", "2d": HERE / "scripts/rand_poisson2d.py"}
WORLD_GEN = WORLD_GENS["3d"]
DEFAULT_CONTROLLER = "/home/arl/nCBF3D/nCBF3D/G_ROS_interface/baselines/sim_node_lidar_regression.py"


# ──────────────────────────────────────────────────────────────────────────────
# World pool
# ──────────────────────────────────────────────────────────────────────────────
def build_world_pool(n, density, sphere_radius, prefix="ablpar", world_type="3d"):
    """
    Generate n distinct worlds in parallel, each under its own name: the SDF goes
    to the install share dir as <name>.sdf and references its own mesh
    environment_assets/random_spheres_<name>.dae by absolute path.
    Returns the list of world names to pass as `world:=` / world_override.
    """
    worlds_dst_dir = INSTALL_RES / "worlds"
    worlds_dst_dir.mkdir(parents=True, exist_ok=True)
    names = [f"{prefix}_{k:03d}" for k in range(n)]

    # Each generator process seeds itself from OS entropy, so the worlds differ, unless WORLD_SEED_BASE is set:
    # then world k gets the base seed WORLD_SEED_BASE + 10 k (rand_poisson*.py seeds chunk j with seed + j), the
    # scheme of the double-integrator benchmark (neural_method_ablation_2d/double_integrator, world_seed), so
    # both simulate the same worlds.
    seed_base = os.environ.get("WORLD_SEED_BASE")
    radius_range = os.environ.get("WORLD_PILLAR_RADIUS_RANGE")

    def generate(name):
        cmd = [sys.executable, str(WORLD_GENS[world_type]), "-r", str(density), "-sr", str(sphere_radius),
               "--name", name, "--world_dir", str(worlds_dst_dir)]
        if seed_base is not None:
            cmd += ["-s", str(int(seed_base) + 10 * names.index(name))]
        # WORLD_PILLAR_RADIUS_RANGE="lo,hi" (2d worlds): one radius per pillar, uniform in [lo, hi]
        if radius_range is not None and world_type == "2d":
            cmd += ["--pillar_radius_range", *radius_range.split(",")]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)

    t0 = time.time()
    with ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 2) // 2)) as pool:
        list(pool.map(generate, names))
    print(f"  generated {n} {world_type} worlds (density {density}, r {sphere_radius}) in {time.time() - t0:.0f} s"
          + (f", seeds {int(seed_base)} + 10 k" if seed_base is not None else ""), flush=True)
    return names


def clear_world_pool(prefix="ablpar"):
    for p in (INSTALL_RES / "worlds").glob(f"{prefix}_*.sdf"):
        p.unlink()
    for p in (SRC_RES / "environment_assets").glob(f"random_spheres_{prefix}_*.dae"):
        p.unlink()
    for p in (SRC_RES / "environment_assets").glob(f"random_pillars_{prefix}_*.dae"):
        p.unlink()


# ──────────────────────────────────────────────────────────────────────────────
# Worker: runs its assigned items inside one isolated ROS domain
# ──────────────────────────────────────────────────────────────────────────────
# retries of a run that ended in ERROR, and the wall time after which a run whose
# drone has not reached the takeoff point counts as stalled (see sim_runner.run_single)
RETRIES = 2
ARM_TIMEOUT_S = 90


def run_worker(work_path, out_path):
    sys.path.insert(0, str(HERE))
    from sim_runner import run_single           # imported AFTER the env is set

    work = json.loads(Path(work_path).read_text())
    out = []
    for item in work["items"]:
        t0 = time.time()
        try:
            # an ERROR run never flew (startup stall, crash), so retrying it on the same
            # world does not bias the outcome statistics
            for attempt in range(1, RETRIES + 2):
                r = run_single(
                    controller_script=work["controller"],
                    config_path=item["config"],
                    world_override=item["world"],
                    headless_override=True,
                    timeout_override=work["timeout"],
                    rtf_override=work["rtf"],
                )
                if r.exit_code.name != "ERROR":
                    break
                print(f"  [!] attempt {attempt} on {item['world']} ended in ERROR", flush=True)
            out.append(dict(config=item["config"], world=item["world"],
                            lockstep=os.environ.get("RMF_LIDAR_LOCKSTEP") == "1",
                            attempts=attempt,
                            outcome=r.exit_code.name, max_x_m=round(r.max_x, 3),
                            mean_v_mps=round(r.mean_velocity, 3),
                            max_v_mps=round(r.max_velocity, 3),
                            duration_s=round(r.duration_s, 2),
                            mean_int=round(r.mean_intervention, 4),
                            **r.filter_record(),
                            wall_s=round(time.time() - t0, 1)))
        except Exception as e:                   # one bad run must not kill the slot
            out.append(dict(config=item["config"], world=item["world"],
                            outcome="ERROR", error=repr(e),
                            max_x_m=0.0, mean_v_mps=0.0, max_v_mps=0.0,
                            duration_s=0.0, mean_int=0.0,
                            wall_s=round(time.time() - t0, 1)))
        Path(out_path).write_text(json.dumps(out, indent=1))   # flush as we go
    Path(out_path).write_text(json.dumps(out, indent=1))


def _pct(rate):
    return "-" if rate is None else f"{rate*100:.1f}%"


# ──────────────────────────────────────────────────────────────────────────────
# Driver
# ──────────────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="Run ablation settings across N parallel Gazebo environments")
    ap.add_argument("--configs", nargs="+", help="per-setting YAML configs (required in driver mode)")
    ap.add_argument("--density", type=float, default=2.0)
    ap.add_argument("--sphere-radius", type=float, default=0.5)
    ap.add_argument("--runs", type=int, default=10, help="runs per setting")
    ap.add_argument("--slots", type=int, default=4, help="parallel environments")
    ap.add_argument("--outdir", default="results_parallel")
    ap.add_argument("--controller", default=DEFAULT_CONTROLLER)
    ap.add_argument("--timeout", type=float, default=100.0)
    ap.add_argument("--rtf", type=float, default=None,
                    help="real-time factor of every environment (default: the configs' simulation.real_time_factor). "
                         "The sensing delay in sim time scales with it; compare scan_age_* against a 1-slot run")
    ap.add_argument("--no-lockstep", action="store_true",
                    help="run the simulations free (sequential scheme) instead of in lockstep with the lidar")
    ap.add_argument("--domain-base", type=int, default=20, help="first ROS_DOMAIN_ID (0-101 is the safe range)")
    ap.add_argument("--keep-worlds", action="store_true")
    ap.add_argument("--world-type", choices=sorted(WORLD_GENS), default="3d",
                    help="3d: spheres (rand_poisson3d.py, default); 2d: vertical pillars (rand_poisson2d.py)")
    # worker mode
    ap.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--work", help=argparse.SUPPRESS)
    ap.add_argument("--out", help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.worker:
        run_worker(args.work, args.out)
        return

    if not args.configs:
        ap.error("--configs is required")

    if args.domain_base + args.slots > 101:
        sys.exit(f"ROS_DOMAIN_ID {args.domain_base}..{args.domain_base+args.slots-1} exceeds the Linux-safe range (0-101)")

    configs = [str(Path(c).resolve()) for c in args.configs]
    outdir = Path(args.outdir).resolve(); outdir.mkdir(parents=True, exist_ok=True)
    # per batch, so a sweep over densities and radii keeps the logs of every batch
    scratch = outdir / "_slots" / f"r{args.density}_sr{args.sphere_radius}"; scratch.mkdir(parents=True, exist_ok=True)

    print(f"\n{'='*70}\n  PARALLEL ABLATION — {len(configs)} settings x {args.runs} runs "
          f"across {args.slots} environments\n{'='*70}")
    print(f"  density {args.density}, sphere radius {args.sphere_radius}, "
          f"real-time factor {args.rtf if args.rtf is not None else 'from config'}, "
          f"lidar lockstep {'off' if args.no_lockstep else 'on'}, "
          f"ROS_DOMAIN_ID {args.domain_base}..{args.domain_base+args.slots-1}\n")

    print(f"  Building a shared pool of {args.runs} worlds (all settings replay the same pool)")
    # Fast DDS leaves the shared-memory segments of killed processes behind in /dev/shm
    # (thousands over a sweep); a suspected cause of nodes that silently stop receiving
    # a topic. Only segments no live process holds are removed, so other slots are safe
    subprocess.run("fastdds shm clean", shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # named after the first domain, so invocations on disjoint domains can run side by side
    pool_prefix = f"ablpar{args.domain_base}"
    worlds = build_world_pool(args.runs, args.density, args.sphere_radius, prefix=pool_prefix,
                              world_type=args.world_type)

    # round-robin so every slot gets a mix of settings; if a slot dies, the loss
    # is spread over settings rather than wiping one out
    items = [dict(config=c, world=w) for c in configs for w in worlds]
    slots = [items[i::args.slots] for i in range(args.slots)]

    procs = []
    t0 = time.time()
    for i, chunk in enumerate(slots):
        if not chunk:
            continue
        wp, op = scratch / f"work{i}.json", scratch / f"out{i}.json"
        wp.write_text(json.dumps(dict(controller=args.controller, timeout=args.timeout, rtf=args.rtf, items=chunk)))
        env = dict(os.environ)
        env["ROS_DOMAIN_ID"] = str(args.domain_base + i)
        env["GZ_PARTITION"] = f"ablpar{args.domain_base + i}"
        env["SIM_RUNNER_NO_GLOBAL_SWEEP"] = "1"
        env["SIM_RUNNER_ARM_TIMEOUT_S"] = str(ARM_TIMEOUT_S)
        if args.no_lockstep:
            env.pop("RMF_LIDAR_LOCKSTEP", None)
        else:
            env["RMF_LIDAR_LOCKSTEP"] = "1"
        log = open(scratch / f"slot{i}.log", "w")
        procs.append((i, subprocess.Popen(
            [sys.executable, "-u", str(Path(__file__).resolve()), "--worker",
             "--work", str(wp), "--out", str(op)],
            cwd=str(WS), env=env, stdout=log, stderr=subprocess.STDOUT), op, log))
        print(f"  slot {i}: {len(chunk):3d} runs, ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']}, "
              f"GZ_PARTITION={env['GZ_PARTITION']}")

    print(f"\n  waiting for {len(procs)} slots...")
    try:
        for i, p, _, _ in procs:
            p.wait()
            print(f"  slot {i} finished ({(time.time()-t0)/60:.1f} min elapsed)")
    except KeyboardInterrupt:
        print("\n  interrupted — terminating slots")
        for _, p, _, _ in procs:
            p.terminate()                    # SIGTERM; sim_runner now cleans up on it
        for _, p, _, _ in procs:
            p.wait()
    finally:
        for _, _, _, log in procs:
            log.close()

    # ── merge, in run_experiment's own format so existing analysis just works
    sys.path.insert(0, str(HERE))
    from run_experiment import compute_stats, _save_results
    from sim_runner import RunResult, ExitCode

    allruns = []
    for _, _, op, _ in procs:
        if op.exists():
            allruns += json.loads(op.read_text())

    print(f"\n{'='*70}\n  RESULTS — {len(allruns)} runs in {(time.time()-t0)/60:.1f} min\n{'='*70}")
    print(f"  {'setting':>28} | {'n':>3} {'ok':>3} {'coll':>4} {'t/o':>4} {'err':>4} | "
          f"{'mean max-x':>10} {'mean v':>7} {'infeas':>7} {'h<0':>6} {'depth':>6} {'age p95':>8}")
    print("  " + "-" * 110)
    for c in configs:
        rs = [r for r in allruns if r["config"] == c]
        res = []
        for r in rs:
            rr = RunResult()
            rr.exit_code = getattr(ExitCode, r["outcome"], ExitCode.ERROR)
            rr.max_x = r["max_x_m"]; rr.mean_v_record = r["mean_v_mps"]; rr.max_v_record = r["max_v_mps"]
            rr.interventions = [r["mean_int"]]; rr.duration_s = r["duration_s"]
            rr.success = r["outcome"] == "SUCCESS"; rr.collision = r["outcome"] == "COLLISION"
            rr.timeout = r["outcome"] == "TIMEOUT"
            rr.load_filter_record(r)
            res.append(rr)
        stats = compute_stats(res)
        stats.runs = rs
        tag = Path(c).stem
        d = outdir / tag; d.mkdir(exist_ok=True)
        _save_results(stats, str(d / f"results_r{args.density}.json"))
        n = stats.n_runs
        print(f"  {tag:>28} | {n:>3} {round(stats.success_rate*n):>3} "
              f"{round(stats.collision_rate*n):>4} {round(stats.timeout_rate*n):>4} "
              f"{round(stats.error_rate*n):>4} | {stats.mean_max_x:>10.2f} {stats.mean_velocity:>7.2f} "
              f"{_pct(stats.mean_infeasible_rate):>7} {_pct(stats.mean_unsafe_rate):>6} "
              f"{'-' if stats.h_depth_mean is None else f'{stats.h_depth_mean:.3f}':>6} "
              f"{'-' if stats.mean_scan_age_p95_ms is None else f'{stats.mean_scan_age_p95_ms:.0f} ms':>8}")

    if not args.keep_worlds:
        clear_world_pool(pool_prefix)
    print()


if __name__ == "__main__":
    main()
