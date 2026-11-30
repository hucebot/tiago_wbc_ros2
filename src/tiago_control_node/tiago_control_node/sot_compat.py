"""Import shim for the two OpenSoT distributions.

* pip wheels (``pip install pyopensot``, v5+): the model layer is
  ``opensot_model_interface`` and collision avoidance lives under
  ``pyopensot.pyopensot_collision``.
* cmake/source install (the original base image): ``xbot2_interface`` and a
  top-level ``pyopensot_collision`` module.

Everything else (``pyopensot.tasks`` / ``pyopensot.constraints`` / ``iHQP``) has
the same name in both, so only these symbols go through here.
"""

# pyopensot first: the collision bindings derive from types it registers
# (otherwise: 'referenced unknown base type OpenSoT::Constraint<...>').
import pyopensot  # noqa: F401

try:  # pip wheels
    from opensot_model_interface import pyaffine3, pyxbot2_collision
    from opensot_model_interface import pyxbot2_interface as xbi
    from pyopensot.pyopensot_collision.constraints.velocity import CollisionAvoidance

    OPENSOT_DIST = "pip"
except ImportError:  # cmake / source build
    from pyopensot_collision.constraints.velocity import CollisionAvoidance
    from xbot2_interface import pyaffine3, pyxbot2_collision
    from xbot2_interface import pyxbot2_interface as xbi

    OPENSOT_DIST = "source"

__all__ = ["CollisionAvoidance", "OPENSOT_DIST", "pyaffine3", "pyxbot2_collision", "xbi"]
