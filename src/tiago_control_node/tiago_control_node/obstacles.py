"""External obstacles: visualization_msgs/Marker -> OpenSoT collision shapes.

`ObstacleSet` keeps the obstacle bookkeeping that both solver nodes used to
duplicate: markers arrive from a callback (`update`), and once per tick `sync`
adds new shapes to the collision constraint and switches them on/off. Works on
any object with Marker's fields, so it needs no ROS import.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from opensot_model_interface import pyaffine3, pyxbot2_collision
from scipy.spatial.transform import Rotation as R

# visualization_msgs/Marker type and action constants
CUBE, SPHERE, CYLINDER, TRIANGLE_LIST = 1, 2, 3, 11
ADD_OR_MODIFY, DELETE, DELETEALL = 0, 2, 3


@dataclass
class ObstacleData:
    marker: Any
    status: str  # "PENDING_ADD", "ACTIVE", "PENDING_DELETE"


def marker_to_shape(m):
    """Collision shape for a Marker, or None for unsupported types."""
    if m.type == CUBE:
        shape = pyxbot2_collision.shape.Box()
        shape.size = np.array([m.scale.x, m.scale.y, m.scale.z])
    elif m.type == SPHERE:
        shape = pyxbot2_collision.shape.Sphere()
        shape.radius = m.scale.x / 2.0
    elif m.type == CYLINDER:
        shape = pyxbot2_collision.shape.Cylinder()
        shape.radius = m.scale.x / 2.0
        shape.length = m.scale.z
    elif m.type == TRIANGLE_LIST:
        shape = pyxbot2_collision.shape.MeshRaw()
        shape.vertices = np.array([[p.x, p.y, p.z] for p in m.points])
        shape.triangles = np.arange(len(m.points), dtype=np.int32).reshape((-1, 3))
        shape.convex = True
    else:
        return None
    return shape


def marker_pose(m):
    """Marker pose as an Affine3 (world frame)."""
    w_T_c = pyaffine3.Affine3()
    w_T_c.translation = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
    o = m.pose.orientation
    w_T_c.linear = R.from_quat([o.x, o.y, o.z, o.w]).as_matrix()
    return w_T_c


class ObstacleSet:
    def __init__(self):
        self.items: dict = {}  # obstacle id -> ObstacleData

    @staticmethod
    def obstacle_id(marker) -> str:
        return f"ext_{marker.ns}_{marker.id}"

    def update(self, markers) -> None:
        """Queue adds / deletes from a MarkerArray's markers (callback side)."""
        for m in markers:
            oid = self.obstacle_id(m)
            if m.action in (DELETE, DELETEALL):
                if oid in self.items:
                    self.items[oid].status = "PENDING_DELETE"
            elif m.action == ADD_OR_MODIFY:
                self.items[oid] = ObstacleData(marker=m, status="PENDING_ADD")

    def sync(self, collision, enabled: bool) -> None:
        """Apply queued changes to the collision constraint (control-loop side)."""
        if collision is None:
            return
        for oid, obs in list(self.items.items()):
            if obs.status == "PENDING_DELETE":
                collision.setCollisionShapeActive(oid, False)
                del self.items[oid]
                continue
            if obs.status == "PENDING_ADD":
                shape = marker_to_shape(obs.marker)
                if shape is not None:
                    collision.addCollisionShape(oid, "world", shape, marker_pose(obs.marker), [])
                    obs.status = "ACTIVE"
            if obs.status == "ACTIVE":
                collision.setCollisionShapeActive(oid, enabled)

    def active_markers(self) -> list:
        return [obs.marker for obs in self.items.values() if obs.status == "ACTIVE"]
