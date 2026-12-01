"""Offline analytical kinematics. This package has no motor or network interface."""
from .model import Arm, IKError

__all__ = ["Arm", "IKError"]
