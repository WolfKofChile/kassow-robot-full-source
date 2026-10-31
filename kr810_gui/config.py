"""Backward-compatible settings imports.

New code should import from :mod:`kr810_gui.settings` or a specific settings
module. Existing callers may continue importing names from this module.
"""

from .settings import *
