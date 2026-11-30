#!/usr/bin/env python3
"""OpenSoT QP benchmark for the whole-body controller (any robot in robots.yaml).

Builds the controller's own stack (``tiago_control_node.wbc_stack.build_stack``
with the robot profile and the node's params.yaml gains), drives it with
scripted target poses without ROS, and times every phase of the control tick:

    model   : model.setJointPosition(q) + model.update()
    refs    : python-side reference updates (Cartesian targets, gaze, base twist)
    stack   : stack.update()        -- task/constraint Jacobians, collision distances
    solve   : solver.solve()        -- the iHQP cascade (one QP per priority level)
    integ   : model.sum(q, dq)
    total   : all of the above

Each scenario starts from the same home configuration with a freshly built
model + stack + solver, so runs are deterministic and comparable tick by tick
(the joint trajectory is stored for an equivalence check). Needs the package
importable (pixi run / a built workspace).

The pip-vs-source comparison of benchmark/README.md used the standalone version
of this script at commit 2e425bc (it also ran on the cmake build's module names).
"""

import argparse
import gc
import hashlib
import json
import os
import platform
import sys
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

T_IMPORT0 = time.perf_counter()
import pyopensot as pysot  # noqa: E402
from opensot_model_interface import pyaffine3, pyxbot2_collision  # noqa: E402
from opensot_model_interface import pyxbot2_interface as xbi  # noqa: E402
from tiago_control_node.robots import load_profile, profiles_path  # noqa: E402
from tiago_control_node.utils import load_home_poses, q_index_map  # noqa: E402
from tiago_control_node.wbc_stack import Gains, build_stack  # noqa: E402

T_IMPORT = time.perf_counter() - T_IMPORT0
DIST = "pip"
DT = 0.01
PHASES = ("model", "refs", "stack", "solve", "integ", "total")
PROFILE = None  # set in main()
GAINS = None


def node_gains(profile):
    """Gains as the node gets them: params.yaml section of the profile's node name."""
    path = os.path.join(os.path.dirname(profiles_path()), "params.yaml")
    with open(path) as f:
        params = (
            (yaml.safe_load(f) or {}).get(f"/**/{profile.node_name}", {}).get("ros__parameters", {})
        )
    lam = params.get("lambdas", {})
    d = Gains()
    return Gains(
        gripper_left=lam.get("gripper_left", d.gripper_left),
        gripper_right=lam.get("gripper_right", d.gripper_right),
        postural=lam.get("postural", d.postural),
        base=lam.get("base", d.base),
        gaze=lam.get("gaze", profile.gaze_lambda),
    )


def home_q(model, home):
    q = np.zeros(model.getJointPosition().size)
    q[3:7] = [0.0, 0.0, 0.0, 1.0]
    jmap = {"torso_lift_joint": home["torso"][0]}
    for i, v in enumerate(home["arm_left"]):
        jmap[f"arm_left_{i + 1}_joint"] = v
    for i, v in enumerate(home["arm_right"]):
        jmap[f"arm_right_{i + 1}_joint"] = v
    for i, v in enumerate(home["head"]):
        jmap[f"head_{i + 1}_joint"] = v
    for name, idx in q_index_map(model).items():
        if "wheel" in name:
            q[idx], q[idx + 1] = 1.0, 0.0  # (cos, sin) of 0 rad
        elif name in jmap:
            q[idx] = jmap[name]
    return q


# ----------------------------------------------------------------------------
# Scenarios: targets are expressed in base_link, like the node's arm tasks.
# Each returns, per tick k: (pose_left | None, pose_right | None, twist[vx,vy,wz])
# where pose = (p[3], R[3x3]).  `ee0` are the home poses of both grippers.
# ----------------------------------------------------------------------------
def _rot(axis, deg):
    return R.from_rotvec(np.deg2rad(deg) * np.asarray(axis, float)).as_matrix()


def sc_hold(ee0, n):
    """No teleop input: the node pins both arm references to the current pose."""
    return [(None, None, (0.0, 0.0, 0.0))] * n


def sc_reach(ee0, n):
    """Step targets: 8 waypoints/arm, 1.5 s each (marker 'teleports' / goal pose)."""
    offs = [  # dx, dy (left; mirrored for right), dz, rot-axis, deg
        (0.15, 0.00, 0.00, (0, 0, 1), 0),
        (0.15, 0.10, 0.10, (0, 0, 1), 20),
        (0.05, 0.15, -0.10, (1, 0, 0), 25),
        (0.20, -0.05, 0.05, (0, 1, 0), -20),
        (0.10, 0.05, 0.20, (0, 0, 1), -30),
        (0.25, 0.00, -0.05, (1, 1, 0), 15),
        (0.00, 0.10, 0.00, (0, 0, 1), 0),
        (0.00, 0.00, 0.00, (0, 0, 1), 0),
    ]
    seg = n // len(offs)
    out = []
    for k in range(n):
        dx, dy, dz, ax, deg = offs[min(k // seg, len(offs) - 1)]
        (pl, Rl), (pr, Rr) = ee0
        tl = (pl + [dx, dy, dz], _rot(ax, deg) @ Rl)
        tr = (pr + [dx, -dy, dz], _rot([ax[0], -ax[1], ax[2]], -deg) @ Rr)
        out.append((tl, tr, (0.0, 0.0, 0.0)))
    return out


def _circle(ee0, k, r=0.08, period=4.0):
    (pl, Rl), (pr, Rr) = ee0
    th = 2 * np.pi * k * DT / period
    c = np.array([0.12, 0.0, 0.0])  # circle centred 12 cm in front of home
    dl = c + r * np.array([0.0, np.cos(th) - 1.0, np.sin(th)])
    dr = c + r * np.array([0.0, -(np.cos(th) - 1.0), np.sin(th + np.pi)])
    return (pl + dl, Rl), (pr + dr, Rr)


def sc_circle(ee0, n):
    """Continuous streaming target (teleop / marker drag): circles, 4 s period."""
    return [(*_circle(ee0, k), (0.0, 0.0, 0.0)) for k in range(n)]


def sc_self_collision(ee0, n):
    """Both grippers commanded across the midline -> self-collision pairs active."""
    (pl, Rl), (pr, Rr) = ee0
    mid = 0.5 * (pl + pr) + [0.20, 0.0, 0.0]
    out = []
    for k in range(n):
        a = min(1.0, k / (n * 0.3))  # ramp in over the first 30 %
        tl = ((1 - a) * pl + a * (mid + [0, -0.12, 0]), Rl)
        tr = ((1 - a) * pr + a * (mid + [0, 0.12, 0]), Rr)
        out.append((tl, tr, (0.0, 0.0, 0.0)))
    return out


def sc_obstacle(ee0, n):
    """Push both grippers forward into an external box (env collision active)."""
    (pl, Rl), (pr, Rr) = ee0
    out = []
    for k in range(n):
        a = min(1.0, k / (n * 0.3))
        d = np.array([0.40 * a, 0.0, 0.05 * np.sin(2 * np.pi * k * DT / 3.0)])
        out.append(((pl + d, Rl), (pr + d, Rr), (0.0, 0.0, 0.0)))
    return out


def sc_base_drive(ee0, n):
    """Base twist (omni) while the arms track circles -- whole-body motion."""
    return [(*_circle(ee0, k), (0.3, 0.1, 0.4)) for k in range(n)]


SCENARIOS = {
    "hold": (sc_hold, 300),
    "reach": (sc_reach, 1200),
    "circle": (sc_circle, 800),
    "self_collision": (sc_self_collision, 600),
    "obstacle": (sc_obstacle, 600),
    "base_drive": (sc_base_drive, 600),
}


def add_obstacle(ca, model):
    """Thin wall 30 cm in front of the grippers' home position (world frame)."""
    fr = PROFILE.frames
    pl = model.getPose(fr.left, fr.world).translation
    pr = model.getPose(fr.right, fr.world).translation
    c = 0.5 * (np.asarray(pl) + np.asarray(pr))
    box = pyxbot2_collision.shape.Box()
    box.size = np.array([0.05, 1.0, 0.8])
    T = pyaffine3.Affine3()
    T.translation = np.array([c[0] + 0.30, 0.0, c[2]])
    T.linear = np.eye(3)
    ca.addCollisionShape("ext_bench_box", "world", box, T, [])
    ca.setCollisionShapeActive("ext_bench_box", True)


def set_cart_ref(task, p, Rm):
    ref = task.getReference()[0]
    ref.translation = p
    ref.linear = Rm
    task.setReference(ref, np.zeros(6))


def run_scenario(name, urdf, home, backend, paced, scale=1.0):
    fn, n = SCENARIOS[name]
    n = max(40, int(round(n * scale)))
    fr = PROFILE.frames
    FRAME_L, FRAME_R, FRAME_BASE, ARM_BASE = fr.left, fr.right, fr.base, fr.arm_task_base
    t0 = time.perf_counter()
    model = xbi.ModelInterface2(urdf)
    q = home_q(model, home)
    model.setJointPosition(q)
    model.update()
    t1 = time.perf_counter()
    wbc = build_stack(model, PROFILE, GAINS, DT, urdf, backend=backend)
    solver, stack, tasks, ca = wbc.solver, wbc.stack, wbc.tasks, wbc.collision
    gaze = tasks.get("gaze")
    if name == "obstacle" and ca is not None:
        add_obstacle(ca, model)
    t2 = time.perf_counter()

    ee0 = [
        (
            np.array(model.getPose(f, ARM_BASE).translation),
            np.array(model.getPose(f, ARM_BASE).linear),
        )
        for f in (FRAME_L, FRAME_R)
    ]
    traj = fn(ee0, n)

    ns = {p: np.zeros(n, dtype=np.int64) for p in PHASES}
    witness_ns = np.zeros(n, dtype=np.int64)
    err_l, err_r, min_dist = np.zeros(n), np.zeros(n), np.full(n, np.nan)
    dq_norm, qs = np.zeros(n), np.zeros((n, q.size))
    fails = 0
    pc = time.perf_counter_ns

    for k in range(n):
        tick0 = pc()
        tl, tr, tw = traj[k]

        a = pc()
        model.setJointPosition(q)
        model.update()
        b = pc()
        ns["model"][k] = b - a

        a = pc()
        if gaze is not None:
            gaze.setGaze(model.getPose(FRAME_R, FRAME_BASE))
        for tgt, task, frame in ((tl, tasks["left"], FRAME_L), (tr, tasks["right"], FRAME_R)):
            if tgt is None:  # node's _hold_cartesian
                cur = model.getPose(frame, ARM_BASE)
                set_cart_ref(task, cur.translation, cur.linear)
            else:
                set_cart_ref(task, tgt[0], tgt[1])
        if gaze is not None:
            gd = gaze.getTaskSize()
            gaze.setLambda(GAINS.gaze)
            gaze.setWeight(np.eye(gd))
        tasks["base"].setVelocityLocalReference(
            np.array([tw[0] * DT, tw[1] * DT, 0, 0, 0, tw[2] * DT]).reshape(6, 1)
        )
        b = pc()
        ns["refs"][k] = b - a

        a = pc()
        stack.update()
        b = pc()
        ns["stack"][k] = b - a

        a = pc()
        try:
            dq = solver.solve()
        except Exception:  # noqa: BLE001 -- solver raises plain RuntimeError
            fails += 1
            dq = np.zeros(model.getNv())
        b = pc()
        ns["solve"][k] = b - a

        a = pc()
        q = model.sum(q, dq)
        b = pc()
        ns["integ"][k] = b - a
        ns["total"][k] = b - tick0

        # --- not timed: diagnostics ---
        w0 = pc()
        wp = ca.getOrderedWitnessPointVector() if ca is not None else []  # node publishes these
        witness_ns[k] = pc() - w0
        if len(wp):
            min_dist[k] = min(np.linalg.norm(np.asarray(pa) - np.asarray(pb)) for pa, pb in wp)
        for tgt, frame, arr in ((tl, FRAME_L, err_l), (tr, FRAME_R, err_r)):
            if tgt is not None:
                arr[k] = np.linalg.norm(
                    np.asarray(model.getPose(frame, ARM_BASE).translation) - tgt[0]
                )
        dq_norm[k] = np.linalg.norm(dq)
        qs[k] = q

        if paced:
            el = (pc() - tick0) * 1e-9
            if el < DT:
                time.sleep(DT - el)

    return dict(
        n=n,
        fails=fails,
        t_model_load=t1 - t0,
        t_stack_build=t2 - t1,
        phases={p: ns[p] for p in PHASES},
        witness_ns=witness_ns,
        err_l=err_l,
        err_r=err_r,
        min_dist=min_dist,
        dq_norm=dq_norm,
        q=qs,
    )


def versions():
    v = {"python": platform.python_version(), "numpy": np.__version__, "dist": DIST}
    try:
        import importlib.metadata as md

        for pkg in ("pyopensot", "opensot_model_interface", "scipy"):
            try:
                v[pkg] = md.version(pkg)
            except md.PackageNotFoundError:
                pass
    except ImportError:
        pass
    v["pyopensot_file"] = pysot.__file__
    return v


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--robot", default="pro", help="robot profile (config/robots.yaml)")
    ap.add_argument("--backend", default="qpOASES")
    ap.add_argument("--scenarios", default=",".join(SCENARIOS))
    ap.add_argument("--paced", action="store_true", help="sleep to 100 Hz like the node")
    ap.add_argument("--label", default=None, help="tag stored in the result (default: dist)")
    ap.add_argument("--rep", type=int, default=0)
    ap.add_argument(
        "--scale",
        type=float,
        default=1.0,
        help="scale every scenario's length (e.g. 0.25 for slow back-ends)",
    )
    ap.add_argument("--out", required=True, help="output .npz")
    args = ap.parse_args()

    global PROFILE, GAINS
    PROFILE = load_profile(args.robot)
    GAINS = node_gains(PROFILE)
    urdf = PROFILE.load_urdf()
    home = load_home_poses(PROFILE.name)[PROFILE.home]

    # Warm-up (page in the .so's, allocate) -- discarded.
    run_scenario("hold", urdf, home, args.backend, paced=False, scale=min(1.0, args.scale))

    gc.collect()
    gc.disable()
    res = {}
    for sc in args.scenarios.split(","):
        res[sc] = run_scenario(sc, urdf, home, args.backend, args.paced, args.scale)
        r = res[sc]
        tot = r["phases"]["total"][10:] * 1e-3
        sol = r["phases"]["solve"][10:] * 1e-3
        print(
            f"[{DIST:6s} {PROFILE.name:4s} {args.backend:10s} rep{args.rep}] {sc:15s} n={r['n']:5d} "
            f"total med={np.median(tot):7.1f}us p99={np.percentile(tot, 99):7.1f}us | "
            f"solve med={np.median(sol):7.1f}us | fails={r['fails']}",
            flush=True,
        )
    gc.enable()

    meta = dict(
        label=args.label or DIST,
        backend=args.backend,
        paced=args.paced,
        scale=args.scale,
        rep=args.rep,
        versions=versions(),
        t_import=T_IMPORT,
        host=platform.node(),
        cpu_affinity=sorted(os.sched_getaffinity(0)),
        loadavg=os.getloadavg(),
        urdf_md5=hashlib.md5(urdf.encode()).hexdigest(),
        robot=PROFILE.name,
        gains=GAINS.__dict__,
        argv=sys.argv,
    )
    flat = {"meta": np.array(json.dumps(meta))}
    for sc, r in res.items():
        for p, arr in r["phases"].items():
            flat[f"{sc}/ns_{p}"] = arr
        for key in ("witness_ns", "err_l", "err_r", "min_dist", "dq_norm", "q"):
            flat[f"{sc}/{key}"] = r[key]
        flat[f"{sc}/scalars"] = np.array(
            [r["n"], r["fails"], r["t_model_load"], r["t_stack_build"]]
        )
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    np.savez_compressed(args.out, **flat)


if __name__ == "__main__":
    main()
