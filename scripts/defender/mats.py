"""Moved to scripts/carkit/mats.py (shared by every car); this name is kept for the Defender modules."""
import sys
from carkit import mats as _shared

sys.modules[__name__] = _shared
