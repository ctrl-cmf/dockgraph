"""Assemble docked modules into one rigid body and write the merged thrustmix layout."""

from .assemble import Assembly, assemble
from .model import DockgraphError, load, parse

__version__ = "0.1.0"

__all__ = ["Assembly", "assemble", "DockgraphError", "load", "parse", "__version__"]
