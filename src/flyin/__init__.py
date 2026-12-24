"""Fly-in: globally coordinated drone routing simulation."""

import os

# Pygame must never contaminate the movement protocol on stdout.
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

__version__ = "3.1.0"
