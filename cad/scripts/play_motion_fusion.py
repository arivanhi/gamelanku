"""Drive all eight actual Fusion joints from the same clip used by ROS.

run() plays live. play_range() also supports capturing manageable frame batches.
The initial joint pose is restored in a finally block.
"""
import adsk.core
import adsk.fusion
from pathlib import Path
import json
import math
import runpy
import time

ROOT=Path(__file__).resolve().parents[2]
def play_range(start=0,end=None,fps=20,record=False,realtime=True):
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct)
    clip=json.loads((ROOT/'cad/motion/demo_motion.json').read_text())
    assert app.activeDocument.name==clip['source_document'] or d.rootComponent.attributes.itemByName('gamelanku','model_config'),'Open the latest Gamelanku model'
    sample=runpy.run_path(str(ROOT/'ros2/gamelanku_description/scripts/motion_common.py'))['sample_motion']
    joints={j.name:adsk.fusion.RevoluteJointMotion.cast(j.jointMotion) for j in d.rootComponent.asBuiltJoints if j.jointMotion.jointType==1}
    assert set(joints)==set(clip['joint_names'])
    initial={name:j.rotationValue for name,j in joints.items()}
    count=math.ceil(clip['duration_s']*fps)+1
    if end is None:end=count
    assert 0<=start<end<=count
    d.rootComponent.attributes.add('gamelanku','demo_motion_json',json.dumps(clip,separators=(',',':')))
    d.rootComponent.attributes.add('gamelanku','motion_scope','visual demo; not a calibrated hardware controller')
    cam=app.activeViewport.camera; cam.isSmoothTransition=False
    cam.viewOrientation=adsk.core.ViewOrientations.IsoTopRightViewOrientation;cam.isFitView=True
    app.activeViewport.camera=cam;app.activeViewport.fit()
    rows=[];clock=time.perf_counter()
    try:
        for index in range(start,end):
            t=min(index/fps,clip['duration_s']);q,_=sample(clip,t)
            for name,value in zip(clip['joint_names'],q):joints[name].rotationValue=value
            adsk.doEvents();app.activeViewport.refresh()
            if record:
                path=ROOT/f'cad/motion/frames/frame_{index:05d}.png'
                assert app.activeViewport.saveAsImageFile(str(path),1000,850)
                rows.append({'index':index,'time_s':t,'positions':q,
                    'transforms_cm':{o.component.name:list(o.transform2.asArray()) for o in d.rootComponent.occurrences}})
            if realtime:
                delay=(index-start+1)/fps-(time.perf_counter()-clock)
                if delay>0:time.sleep(delay)
    finally:
        for name,value in initial.items():joints[name].rotationValue=value
        adsk.doEvents();app.activeViewport.refresh()
    if record:
        (ROOT/f'cad/motion/fusion_samples_{start:05d}.json').write_text(json.dumps(rows),encoding='utf-8')
    print(f'Fusion motion: frames {start}..{end-1}, {fps} fps, pose restored, elapsed {time.perf_counter()-clock:.1f}s')
    return count

def run(_context: str):
    play_range()
