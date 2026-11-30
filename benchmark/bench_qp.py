#!/usr/bin/env python3
"""OpenSoT QP benchmark for the TIAGo Pro whole-body controller.

Rebuilds *exactly* the stack of ``tiago_pro_opensot_node.setup_opensot_stack``
(same tasks, gains, constraints, collision pairs, env links, eps) without ROS,
then drives it with scripted target poses and times every phase of the control
tick:

    model   : model.setJointPosition(q) + model.update()
    refs    : python-side reference updates (Cartesian targets, gaze, base twist)
    stack   : stack.update()        -- task/constraint Jacobians, collision distances
    solve   : solver.solve()        -- the iHQP cascade (one QP per priority level)
    integ   : model.sum(q, dq)
    total   : all of the above

Works with both OpenSoT distributions (pip wheels / cmake source build).

Each scenario starts from the same home configuration with a freshly built
model + stack + solver, so runs are deterministic and comparable tick by tick
across builds (the joint trajectory is stored for an equivalence check).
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
from pyopensot.constraints.velocity import JointLimits, VelocityLimits  # noqa: E402
from pyopensot.tasks.velocity import Cartesian, Gaze, Manipulability, Postural  # noqa: E402

try:  # pip wheels
    from opensot_model_interface import pyaffine3, pyxbot2_collision  # noqa: E402
    from opensot_model_interface import pyxbot2_interface as xbi  # noqa: E402
    from pyopensot.pyopensot_collision.constraints.velocity import CollisionAvoidance  # noqa: E402

    DIST = "pip"
except ImportError:  # cmake / source build
    from pyopensot_collision.constraints.velocity import CollisionAvoidance  # noqa: E402
    from xbot2_interface import pyaffine3, pyxbot2_collision  # noqa: E402
    from xbot2_interface import pyxbot2_interface as xbi  # noqa: E402

    DIST = "source"
T_IMPORT = time.perf_counter() - T_IMPORT0

# ----------------------------------------------------------------------------
# Node configuration (tiago_pro_opensot_node defaults + config/params.yaml)
# ----------------------------------------------------------------------------
DT = 0.01
EPS_REGULARISATION = 1e10
L_LEFT = L_RIGHT = 0.1
L_POSTURAL = 0.08
L_BASE = 0.1
L_GAZE = 0.3
FRAME_L, FRAME_R = "gripper_left_grasping_link", "gripper_right_grasping_link"
FRAME_BASE, FRAME_WORLD, FRAME_CAM = "base_link", "world", "head_front_camera_link"
ARM_BASE = "base_link"

ENV_LINKS = (
    [f"arm_left_{i}_link" for i in range(1, 8)]
    + [f"arm_right_{i}_link" for i in range(1, 8)]
    + [
        f"gripper_{side}_{part}"
        for side in ("left", "right")
        for part in (
            "base_link",
            "base_finger_left_link",
            "base_finger_right_link",
            "fingertip_left_link",
            "fingertip_right_link",
            "inner_finger_left_link",
            "inner_finger_right_link",
            "outer_finger_left_link",
            "outer_finger_right_link",
        )
    ]
)

PHASES = ("model", "refs", "stack", "solve", "integ", "total")


def q_index_map(model):
    idx, out = 7, {}
    for name in model.getJointNames():
        if name == "reference":
            continue
        out[name] = idx
        idx += 2 if "wheel" in name else 1
    return out


def v_index_map(model):
    idx, out = 6, {}
    for name in model.getJointNames():
        if name == "reference":
            continue
        out[name] = idx
        idx += 1
    return out


def home_q(model, home):
    q = np.zeros(model.getJointPosition().size)
    q[3:7] = [0.0, 0.0, 0.0, 1.0]
    jmap = {"torso_lift_joint": home["torso"][0]}
    for i, v in enumerate(home["arm_left"]):
        jmap[f"arm_left_{i+1}_joint"] = v
    for i, v in enumerate(home["arm_right"]):
        jmap[f"arm_right_{i+1}_joint"] = v
    for i, v in enumerate(home["head"]):
        jmap[f"head_{i+1}_joint"] = v
    for name, idx in q_index_map(model).items():
        if "wheel" in name:
            q[idx], q[idx + 1] = 1.0, 0.0  # (cos, sin) of 0 rad
        elif name in jmap:
            q[idx] = jmap[name]
    return q


def build_stack(model, urdf, pairs_json, backend):
    """Mirror of tiago_pro_opensot_node.setup_opensot_stack (gaze enabled)."""
    g_left = Cartesian("gripper_left_marker", model, FRAME_L, ARM_BASE)
    g_left.setLambda(L_LEFT)
    g_right = Cartesian("gripper_right_marker", model, FRAME_R, ARM_BASE)
    g_right.setLambda(L_RIGHT)
    base = Cartesian("Cartesian_Base", model, FRAME_BASE, FRAME_WORLD)
    base.rotateToLocal(True)
    base.setLambda(0.0)

    postural = Postural(model)
    postural.setLambda(L_POSTURAL)
    q_homing = Postural(model)
    q_homing.setWeight(0.0)

    manip_left = Manipulability(model, g_left)
    manip_right = Manipulability(model, g_right)
    gaze = Gaze("Gaze", model, FRAME_BASE, FRAME_CAM)

    qmin, qmax = model.getJointLimits()
    qmax_p, qmin_p = np.copy(qmax), np.copy(qmin)
    for name, idx in v_index_map(model).items():
        if ("arm_left" in name or "arm_right" in name) and idx < len(qmax):
            rng = qmax[idx] - qmin[idx]
            qmax_p[idx] = qmax[idx] - rng * 0.025
            qmin_p[idx] = qmin[idx] + rng * 0.025
    qlims = JointLimits(model, qmax_p, qmin_p)
    dqlims = VelocityLimits(model, model.getVelocityLimits(), DT)
    base_con = Cartesian("Base_Con", model, FRAME_BASE, FRAME_WORLD)
    base_con.setLambda(L_BASE)

    ca = CollisionAvoidance(model, max_pairs=1000, collision_urdf=urdf)
    ca.setCollisionList({tuple(sorted(p)) for p in pairs_json["collision_list"]})
    ca.setLinksVsEnvironment(set(ENV_LINKS))
    ca.setDetectionThreshold(0.5)

    top = g_left + g_right + base % [0, 1, 5] + q_homing + gaze
    stack = (
        (top / (postural[6:] + 0.005 * manip_left + 0.005 * manip_right))
        << qlims
        << dqlims
        << ca
        << base_con % [2, 3, 4]
    )
    be = getattr(pysot.solver_back_ends, backend)
    solver = pysot.iHQP(stack, eps_regularisation=EPS_REGULARISATION, be_solver=be)
    tasks = dict(left=g_left, right=g_right, base=base, gaze=gaze, postural=postural)
    return solver, stack, tasks, ca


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
    pl = model.getPose(FRAME_L, FRAME_WORLD).translation
    pr = model.getPose(FRAME_R, FRAME_WORLD).translation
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


def run_scenario(name, urdf, pairs, home, backend, paced, scale=1.0):
    fn, n = SCENARIOS[name]
    n = max(40, int(round(n * scale)))
    t0 = time.perf_counter()
    model = xbi.ModelInterface2(urdf)
    q = home_q(model, home)
    model.setJointPosition(q)
    model.update()
    t1 = time.perf_counter()
    solver, stack, tasks, ca = build_stack(model, urdf, pairs, backend)
    if name == "obstacle":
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
        tasks["gaze"].setGaze(model.getPose(FRAME_R, FRAME_BASE))
        for tgt, task, frame in ((tl, tasks["left"], FRAME_L), (tr, tasks["right"], FRAME_R)):
            if tgt is None:  # node's _hold_cartesian
                cur = model.getPose(frame, ARM_BASE)
                set_cart_ref(task, cur.translation, cur.linear)
            else:
                set_cart_ref(task, tgt[0], tgt[1])
        gd = tasks["gaze"].getTaskSize()
        tasks["gaze"].setLambda(L_GAZE)
        tasks["gaze"].setWeight(np.eye(gd))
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
        wp = ca.getOrderedWitnessPointVector()  # the node publishes these every tick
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
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--pairs", required=True, help="tiago_pro_capsules_collision_pairs.json")
    ap.add_argument("--home", required=True, help="config/home_poses.yaml")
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

    urdf = open(args.urdf).read()
    pairs = json.load(open(args.pairs))
    home = yaml.safe_load(open(args.home))["pro"]["home"]

    # Warm-up (page in the .so's, allocate) -- discarded.
    run_scenario("hold", urdf, pairs, home, args.backend, paced=False, scale=min(1.0, args.scale))

    gc.collect()
    gc.disable()
    res = {}
    for sc in args.scenarios.split(","):
        res[sc] = run_scenario(sc, urdf, pairs, home, args.backend, args.paced, args.scale)
        r = res[sc]
        tot = r["phases"]["total"][10:] * 1e-3
        sol = r["phases"]["solve"][10:] * 1e-3
        print(
            f"[{DIST:6s} {args.backend:10s} rep{args.rep}] {sc:15s} n={r['n']:5d} "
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
        pairs_md5=hashlib.md5(open(args.pairs, "rb").read()).hexdigest(),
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
