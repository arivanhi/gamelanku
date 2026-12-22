"""Persist visual travel limits and motion/export metadata on the active design."""
import adsk.core
import adsk.fusion
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
def run(_context: str):
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct)
    cfg=json.loads((ROOT/'cad/model_config.json').read_text())
    assert app.activeDocument.name==cfg['name'] or d.rootComponent.attributes.itemByName('gamelanku','model_config')
    attribute=d.rootComponent.attributes.itemByName('gamelanku','model_config')
    if attribute:attribute.value=json.dumps(cfg)
    for arm in ['left','right']:
        for suffix,bounds in zip(cfg['joint_names'],cfg['joint_limits_visualization_rad']):
            j=next(j for j in d.rootComponent.asBuiltJoints if j.name==arm+'_'+suffix)
            limits=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion).rotationLimits
            limits.minimumValue=bounds[0];limits.maximumValue=bounds[1]
            limits.isMinimumValueEnabled=True;limits.isMaximumValueEnabled=True
            j.attributes.add('gamelanku','limit_scope','visualization only; not measured hardware stops')
    d.rootComponent.attributes.add('gamelanku','motion_script',str(ROOT/'cad/fusion_scripts/GamelankuMotion'))
    d.rootComponent.attributes.add('gamelanku','urdf_export_script',str(ROOT/'cad/fusion_scripts/GamelankuExportURDF'))
    print('Eight joint limits enabled; replay/export entry points attached to the design.')
