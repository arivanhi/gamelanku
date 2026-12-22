"""Fusion Scripts and Add-Ins entry point: replay the saved Gamelanku demo."""
from pathlib import Path
import runpy
def run(context):
    root=Path(__file__).resolve().parents[3]
    runpy.run_path(str(root/'cad/scripts/play_motion_fusion.py'))['run'](context)
