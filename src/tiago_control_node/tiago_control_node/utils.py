"""Small shared helpers (no ROS imports): q / v index maps, home poses, solver eps."""

import os


def load_home_poses(robot_model: str) -> dict:
    """Named home poses for a robot profile key (e.g. "pro", "dual").

    Reads ``config/home_poses.yaml`` (installed share dir, or the source tree when
    the package is not installed). Each value is ``{torso, arm_left, arm_right,
    head}``. Raises RuntimeError if the file or the robot's section is missing.
    """
    import yaml

    path = None
    try:
        from ament_index_python.packages import get_package_share_directory

        path = os.path.join(
            get_package_share_directory("tiago_control_node"), "config", "home_poses.yaml"
        )
    except Exception:  # noqa: BLE001 - not installed
        pass
    if path is None or not os.path.exists(path):
        path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "home_poses.yaml"
        )
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except OSError as e:
        raise RuntimeError(f"Could not read home poses at {path}: {e}") from e

    poses = data.get(robot_model)
    if not poses:
        raise RuntimeError(f"home_poses.yaml has no '{robot_model}' section ({path})")
    return poses


def home_joint_map(config: dict) -> dict:
    """home_poses.yaml entry ({torso, arm_left, arm_right, head}) -> {joint name: angle}."""
    jnt = {}
    for i, v in enumerate(config.get("arm_left", [])):
        jnt[f"arm_left_{i + 1}_joint"] = v
    for i, v in enumerate(config.get("arm_right", [])):
        jnt[f"arm_right_{i + 1}_joint"] = v
    if "torso" in config:
        jnt["torso_lift_joint"] = config["torso"][0]
    for i, v in enumerate(config.get("head", [])):
        jnt[f"head_{i + 1}_joint"] = v
    return jnt


# Tikhonov regularisation for the iHQP solver. Large on purpose: keeps the
# hierarchy well-conditioned and joint velocities small near singularities, at
# the cost of some tracking accuracy.
EPS_REGULARISATION = 1e10


def q_index_map(model) -> dict:
    """joint name -> start index in the configuration vector q.

    q = [3 base translation][4 base quaternion] then one slot per DOF, except
    continuous 'wheel' joints which use 2 slots (cos, sin). Use this for anything
    that indexes into getJointPosition() / the q vector.
    """
    idx, out = 7, {}
    for name in model.getJointNames():
        if name == "reference":
            continue
        out[name] = idx
        idx += 2 if "wheel" in name else 1
    return out


def v_index_map(model) -> dict:
    """joint name -> index in velocity space.

    Covers dq and the nv-sized vectors from getJointLimits() / getVelocityLimits():
    6 floating-base DOF, then 1 per joint (continuous 'wheel' joints are 1 DOF here,
    unlike in q).
    """
    idx, out = 6, {}
    for name in model.getJointNames():
        if name == "reference":
            continue
        out[name] = idx
        idx += 1
    return out
