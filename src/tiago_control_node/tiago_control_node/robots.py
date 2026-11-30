"""Robot profiles (config/robots.yaml) as typed objects.

Everything robot-specific -- frames, capsule model, collision setup, controllers,
grippers -- comes from here, so the solver, the cartesian interface and the
launch file share one source of truth. No ROS or OpenSoT imports: only the
package share lookup needs ament_index.

    profile = load_profile("pro")
    urdf = profile.load_urdf()
    pairs = profile.load_collision_pairs()
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass

import yaml

PACKAGE = "tiago_control_node"


@dataclass(frozen=True)
class Frames:
    left: str
    right: str
    base: str
    world: str
    camera: str
    arm_task_base: str


@dataclass(frozen=True)
class CollisionConfig:
    pairs_json: str | None
    fallback_pairs: tuple
    required: bool
    max_pairs: int
    detection_threshold: float | None
    env_links: tuple | None


@dataclass(frozen=True)
class RobotProfile:
    name: str
    description: str
    node_name: str
    namespace: str
    config_package: str
    capsule_urdf: str
    frames: Frames
    holonomic: bool
    gaze_enabled: bool
    gaze_locked_at_start: bool
    gaze_lambda: float
    collision: CollisionConfig
    joint_limit_margin: float
    padded_joints: tuple
    home: str
    controllers: tuple
    gripper_joints: tuple
    gripper_open: float
    gripper_closed: float

    # --- resources from the config package -------------------------------------
    def config_share(self) -> str:
        from ament_index_python.packages import get_package_share_directory

        return get_package_share_directory(self.config_package)

    def urdf_path(self) -> str:
        return os.path.join(self.config_share(), self.capsule_urdf)

    def load_urdf(self) -> str:
        path = self.urdf_path()
        try:
            with open(path) as f:
                return f.read()
        except OSError as e:
            raise RuntimeError(f"[{self.name}] cannot read capsule URDF {path}: {e}") from e

    def load_collision_pairs(self) -> tuple[set, str]:
        """(pairs, source): self-collision link pairs, each sorted, from the JSON or the fallback."""
        if self.collision.pairs_json:
            path = os.path.join(self.config_share(), self.collision.pairs_json)
            try:
                with open(path) as f:
                    raw = json.load(f)["collision_list"]
                return {tuple(sorted(p)) for p in raw}, path
            except (OSError, KeyError, json.JSONDecodeError):
                pass
        return {
            tuple(sorted(p)) for p in self.collision.fallback_pairs
        }, "robots.yaml fallback_pairs"

    def gripper_joint_names(self, side: str) -> list:
        return [j.format(side=side) for j in self.gripper_joints]


def profiles_path() -> str:
    """robots.yaml: installed share dir first, source tree as fallback (tests, tools)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        path = os.path.join(get_package_share_directory(PACKAGE), "config", "robots.yaml")
        if os.path.exists(path):
            return path
    except Exception:  # noqa: BLE001 - not installed / no ament index
        pass
    return os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "robots.yaml"
    )


def _read(path: str | None) -> dict:
    with open(path or profiles_path()) as f:
        return yaml.safe_load(f) or {}


def available_robots(path: str | None = None) -> list:
    return sorted(_read(path))


def load_profile(name: str, path: str | None = None) -> RobotProfile:
    data = _read(path)
    if name not in data:
        raise KeyError(f"unknown robot_model {name!r}; robots.yaml defines {sorted(data)}")
    d = data[name]
    try:
        fr, gz, col, jl, gr = (
            d["frames"],
            d["gaze"],
            d["collision"],
            d["joint_limits"],
            d["grippers"],
        )
        env = col.get("env_links")
        thr = col.get("detection_threshold")
        return RobotProfile(
            name=name,
            description=d.get("description", name),
            node_name=d["node_name"],
            namespace=d["namespace"],
            config_package=d["config_package"],
            capsule_urdf=d["capsule_urdf"],
            frames=Frames(
                left=fr["left"],
                right=fr["right"],
                base=fr["base"],
                world=fr["world"],
                camera=fr["camera"],
                arm_task_base=fr["arm_task_base"],
            ),
            holonomic=bool(d["holonomic"]),
            gaze_enabled=bool(gz["enabled"]),
            gaze_locked_at_start=bool(gz["locked_at_start"]),
            gaze_lambda=float(gz["lambda"]),
            collision=CollisionConfig(
                pairs_json=col.get("pairs_json"),
                fallback_pairs=tuple(tuple(p) for p in (col.get("fallback_pairs") or ())),
                required=bool(col["required"]),
                max_pairs=int(col["max_pairs"]),
                detection_threshold=None if thr is None else float(thr),
                env_links=None if env is None else tuple(env),
            ),
            joint_limit_margin=float(jl["margin"]),
            padded_joints=tuple(jl["padded"]),
            home=d["home"],
            controllers=tuple(d["controllers"]),
            gripper_joints=tuple(gr["joints"]),
            gripper_open=float(gr["open"]),
            gripper_closed=float(gr["closed"]),
        )
    except KeyError as e:
        raise KeyError(f"robots.yaml: profile {name!r} is missing key {e}") from e
