"""One-command export of the active Gamelanku Fusion assembly to a ROS package.

Temporarily drives neutral, reads actual axes/frames, exports native meshes and
URDF, then restores the user's starting joint pose even if an export fails.
"""
import adsk.core
import adsk.fusion
from pathlib import Path
import runpy
import json
import zipfile
import shutil

ROOT=Path(__file__).resolve().parents[2]
def bundle():
    pkg=ROOT/'ros2/gamelanku_description'
    names=set(json.loads((ROOT/'cad/exports/export_report.json').read_text())['meshes'])
    path=ROOT/'ros2/gamelanku_description_motion.zip'
    with zipfile.ZipFile(path,'w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(pkg.rglob('*')):
            if p.is_file() and '__pycache__' not in p.parts and (p.parent.name!='meshes' or p.stem in names):z.write(p,Path(pkg.name)/p.relative_to(pkg))
    with zipfile.ZipFile(path) as z:assert z.testzip() is None
    clip_path=pkg/'config/demo_motion.json'
    if clip_path.exists() and json.loads(clip_path.read_text()).get('motion_style')=='hammer':
        shutil.copyfile(path,ROOT/'ros2/gamelanku_description_hammer.zip')
    return path

def run(_context: str):
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct)
    cfg=json.loads((ROOT/'cad/model_config.json').read_text())
    assert app.activeDocument.name==cfg['name'] or d.rootComponent.attributes.itemByName('gamelanku','model_config'),'Open the latest Gamelanku design'
    motions={j.name:adsk.fusion.RevoluteJointMotion.cast(j.jointMotion) for j in d.rootComponent.asBuiltJoints if not j.isSuppressed and j.jointMotion.jointType==1}
    assert len(motions)==8
    starting={name:m.rotationValue for name,m in motions.items()}
    try:
        for m in motions.values():m.rotationValue=0
        adsk.doEvents()
        runpy.run_path(str(ROOT/'cad/scripts/prepare_motion_fusion.py'))['run'](_context)
        snapshot=runpy.run_path(str(ROOT/'cad/scripts/capture_fusion_kinematics.py'))['run'](_context)
        runpy.run_path(str(ROOT/'cad/scripts/export_fusion.py'))['run'](_context)
        runpy.run_path(str(ROOT/'cad/scripts/generate_ros_description.py'))['run'](snapshot)
        archive=bundle()
    finally:
        for name,value in starting.items():motions[name].rotationValue=value
        adsk.doEvents();app.activeViewport.refresh()
    assert app.activeDocument.save('Motion-ready eight joints and active-assembly URDF export prepared')
    print('URDF READY:',ROOT/'ros2/gamelanku_description/urdf/gamelanku.urdf')
    print('ROS PACKAGE:',archive)
