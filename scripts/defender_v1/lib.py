"""Moved to scripts/carkit/lib.py (shared by every car); this name is kept for the Defender modules."""
import sys
from carkit import lib as _shared

sys.modules[__name__] = _shared
