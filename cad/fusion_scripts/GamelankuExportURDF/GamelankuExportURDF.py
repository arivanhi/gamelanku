"""Fusion Scripts and Add-Ins entry point: export the current robot to URDF."""
from pathlib import Path
import runpy
def run(context):
    root=Path(__file__).resolve().parents[3]
    runpy.run_path(str(root/'cad/scripts/export_ros2_fusion.py'))['run'](context)
