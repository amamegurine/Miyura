# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
bl_info = {"name": "Miyura Rig", "author": "Miyura", "version": (0, 1, 2), "blender": (4, 5, 0), "location": "3D Viewport > Sidebar > Miyura",
           "description": "Deterministic hair and cloth secondary motion: realtime preview and offline bake", "category": "Animation"}
from .ui import register, unregister
