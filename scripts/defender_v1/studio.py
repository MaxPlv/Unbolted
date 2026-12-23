"""Moved to scripts/carkit/studio.py (shared by every car); this name is kept for the Defender modules."""
import sys
from carkit import studio as _shared

sys.modules[__name__] = _shared
