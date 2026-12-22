"""Add the approved 120 mm riser and reposition only the static instrument."""
import adsk.core
import adsk.fusion
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
def run(_context: str):
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct); root=d.rootComponent
    cfg=json.loads((ROOT/'cad/model_config.json').read_text())
    assert app.activeDocument.dataFile.id=='urn:adsk.wipprod:dm.lineage:11xDytrIQwmG9U6MNRsXAQ'
    assert not any(o.component.name=='saron_stand_link' for o in root.occurrences),'Stand already exists'
    saron=next(o for o in root.occurrences if o.component.name=='saron_link')
    base=next(o for o in root.occurrences if o.component.name=='base_link')
    fixed=next(j for j in root.asBuiltJoints if j.name=='saron_fixed_joint')
    assert fixed.jointMotion.jointType==adsk.fusion.JointTypes.RigidJointType
    # Replace only this static relation. No geometry or arm joint is removed.
    assert fixed.deleteMe()
    tf=saron.transform2; tf.translation=adsk.core.Vector3D.create(14,0,12); saron.transform2=tf
    ji=root.asBuiltJoints.createInput(saron,base,None)
    root.asBuiltJoints.add(ji).name='saron_fixed_joint'
    stand_tf=adsk.core.Matrix3D.create(); stand_tf.setWithArray([0,-1,0,14,1,0,0,0,0,0,1,0,0,0,0,1])
    occ=root.occurrences.addNewComponent(stand_tf); c=occ.component; c.name='saron_stand_link'
    feature=c.features.baseFeatures.add(); feature.name='120 mm saron riser'; assert feature.startEdit()
    tmp=adsk.fusion.TemporaryBRepManager.get()
    def box(center,size,name):
        bb=adsk.core.OrientedBoundingBox3D.create(adsk.core.Point3D.create(*[v/10 for v in center]),
             adsk.core.Vector3D.create(1,0,0),adsk.core.Vector3D.create(0,1,0),*[v/10 for v in size])
        body=c.bRepBodies.add(tmp.createBox(bb),feature); body.name=name
        body.appearance=d.appearances.itemByName('Gamelanku steel')
    box((0,0,116.5),(350,140,7),'Saron riser platform')
    for x in [-151,151]:
        for y in [-47,47]:box((x,y,56.5),(18,18,113),'Saron riser leg')
    for y in [-47,47]:box((0,y,18),(320,12,12),'Riser lower cross brace')
    assert feature.finishEdit()
    ji=root.asBuiltJoints.createInput(occ,base,None)
    root.asBuiltJoints.add(ji).name='saron_stand_fixed_joint'
    attr=root.attributes.itemByName('gamelanku','model_config')
    if attr:attr.value=json.dumps(cfg)
    else:root.attributes.add('gamelanku','model_config',json.dumps(cfg))
    app.activeViewport.fit(); app.activeViewport.refresh()
    assert app.activeDocument.save('Added user-approved 120 mm saron stand for motion demo; 8 arm joints preserved')
    print('Saron raised 120 mm, seven riser bodies added, eight revolute arm joints preserved.')
