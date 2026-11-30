"""Each robot profile is consistent with its URDF and builds a solvable stack.

These are the checks to lean on when adding a robot to config/robots.yaml.
"""

import pytest
from tiago_control_node.robots import available_robots, load_profile
from tiago_control_node.utils import home_joint_map, load_home_poses

ROBOTS = available_robots()


@pytest.fixture
def model_for():
    pytest.importorskip("pyopensot")
    xbi = pytest.importorskip("opensot_model_interface.pyxbot2_interface")

    def make(profile):
        try:
            urdf = profile.load_urdf()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"{profile.config_package} not available: {e}")
        return xbi.ModelInterface2(urdf), urdf

    return make


@pytest.mark.parametrize("robot", ROBOTS)
def test_profile_loads_and_home_pose_exists(robot):
    p = load_profile(robot)
    poses = load_home_poses(robot)
    assert p.home in poses, f"home_poses.yaml[{robot}] has no '{p.home}' entry"
    assert home_joint_map(poses[p.home])
    assert p.gripper_joint_names("left")


@pytest.mark.parametrize("robot", ROBOTS)
def test_profile_frames_and_links_exist_in_urdf(model_for, robot):
    p = load_profile(robot)
    model, urdf = model_for(p)
    fr = p.frames
    for frame in (fr.left, fr.right, fr.base, fr.camera, fr.arm_task_base):
        model.getPose(frame, fr.base)  # raises if the link does not exist
    pairs, _ = p.load_collision_pairs()
    assert pairs, "no self-collision pairs"
    links = {a for pair in pairs for a in pair}
    if p.collision.env_links:
        links |= set(p.collision.env_links)
    missing = sorted(link for link in links if f'name="{link}"' not in urdf)
    assert not missing, f"links not in the capsule URDF: {missing[:5]}"


@pytest.mark.parametrize("robot", ROBOTS)
def test_stack_builds_and_solves(model_for, robot):
    from conftest import home_q
    from tiago_control_node.wbc_stack import Gains, build_stack

    p = load_profile(robot)
    model, urdf = model_for(p)
    model.setJointPosition(home_q(model, p))
    model.update()
    wbc = build_stack(model, p, Gains(), 0.01, urdf)
    assert {"left", "right", "base", "postural", "q_homing"} <= set(wbc.tasks)
    assert ("base_nonholonomic" in wbc.tasks) == (not p.holonomic)
    if p.collision.required:
        assert wbc.collision is not None
    wbc.stack.update()
    dq = wbc.solver.solve()
    assert dq.shape == (model.getNv(),)


def _home_pose_cases():
    cases = []
    for robot in ROBOTS:
        for pose in load_home_poses(robot):
            marks = []
            if (robot, pose) == ("dual", "default"):
                marks = [
                    pytest.mark.xfail(reason="arm_*_4_joint=2.35 > padded limit 2.287", strict=True)
                ]
            cases.append(pytest.param(robot, pose, marks=marks, id=f"{robot}-{pose}"))
    return cases


@pytest.mark.parametrize("robot,pose", _home_pose_cases())
def test_home_poses_inside_padded_limits(model_for, robot, pose):
    """A home pose outside the (padded) joint limits can't be reached: homing times out."""
    from tiago_control_node.utils import v_index_map

    p = load_profile(robot)
    model, _ = model_for(p)
    qmin, qmax = model.getJointLimits()
    vidx = v_index_map(model)
    bad = []
    for joint, angle in home_joint_map(load_home_poses(robot)[pose]).items():
        lo, hi = qmin[vidx[joint]], qmax[vidx[joint]]
        if any(s in joint for s in p.padded_joints):
            m = (hi - lo) * p.joint_limit_margin
            lo, hi = lo + m, hi - m
        if not lo - 1e-9 <= angle <= hi + 1e-9:
            bad.append(f"{joint}={angle:.3f} outside [{lo:.3f}, {hi:.3f}]")
    assert not bad, bad
