"""Read the active neutral Fusion assembly and derive a URDF tree and frames."""
import adsk.core
import adsk.fusion
from pathlib import Path
import json
import math

ROOT=Path(__file__).resolve().parents[2]
def mul(a,b):return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def inverse(a):
    r=[[a[j][i] for j in range(3)] for i in range(3)]
    return [r[i]+[-sum(r[i][k]*a[k][3] for k in range(3))] for i in range(3)]+[[0,0,0,1]]
def rpy(a):
    p=math.atan2(-a[2][0],math.hypot(a[0][0],a[1][0]))
    if abs(math.cos(p))>1e-8:return [math.atan2(a[2][1],a[2][2]),p,math.atan2(a[1][0],a[0][0])]
    return [0,p,math.atan2(-a[0][1],a[1][1])]
def xyz(a):return [a[i][3] for i in range(3)]
def matrix_m(occ):
    a=list(occ.transform2.asArray())
    return [[a[i*4+j]*.01 if j==3 and i<3 else a[i*4+j] for j in range(4)] for i in range(4)]

def run(_context: str):
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct); root=d.rootComponent
    cfg=json.loads((ROOT/'cad/model_config.json').read_text())
    assert app.activeDocument.name==cfg['name'] or root.attributes.itemByName('gamelanku','model_config'),'Open the Gamelanku model before export'
    occs={o.component.name:o for o in root.occurrences}
    component_frames={name:matrix_m(o) for name,o in occs.items()}
    active=[j for j in root.asBuiltJoints if not j.isSuppressed]
    revolute=[j for j in active if j.jointMotion.jointType==1]
    assert len(revolute)==8,'Expected eight articulated joints'
    assert all(abs(adsk.fusion.RevoluteJointMotion.cast(j.jointMotion).rotationValue)<1e-6 for j in revolute),'Export in neutral pose'
    frames={'base_link':component_frames['base_link']}; edges=[]; pending=list(active)
    while pending:
        count=len(pending)
        for j in list(pending):
            one,two=j.occurrenceOne.component.name,j.occurrenceTwo.component.name
            if (one in frames)==(two in frames):continue
            parent,child=(two,one) if two in frames else (one,two)
            tf=[row[:] for row in component_frames[child]]
            axis_world=None; limits=None
            if j.jointMotion.jointType==1:
                jm=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
                a=list(j.transform.asArray()); axis_world=[a[i*4+2]*(1 if child==one else -1) for i in range(3)]
                norm=math.sqrt(sum(v*v for v in axis_world)); axis_world=[v/norm for v in axis_world]
                origin=[a[i*4+3]*.01 for i in range(3)]; center=xyz(tf)
                projection=sum((center[i]-origin[i])*axis_world[i] for i in range(3))
                for i in range(3):tf[i][3]=origin[i]+projection*axis_world[i]
                lim=jm.rotationLimits
                assert lim.isMinimumValueEnabled and lim.isMaximumValueEnabled,'Enable visual limits before export'
                limits=[lim.minimumValue,lim.maximumValue] if child==one else [-lim.maximumValue,-lim.minimumValue]
            else:assert j.jointMotion.jointType==0,'Only fixed/revolute joints supported by this robot exporter'
            relative=mul(inverse(frames[parent]),tf)
            axis=[sum(tf[k][i]*axis_world[k] for k in range(3)) for i in range(3)] if axis_world else None
            edges.append({'name':j.name,'parent':parent,'child':child,'type':'revolute' if axis else 'fixed',
                          'origin_m':xyz(relative),'rpy_rad':rpy(relative),'axis':axis,'limits_rad':limits})
            frames[child]=tf; pending.remove(j)
        assert len(pending)<count,'Assembly is disconnected or contains a joint cycle'
    assert set(frames)==set(occs),'Some components are not connected to the grounded base'
    offsets={name:xyz(mul(inverse(frames[name]),component_frames[name])) for name in frames}
    snap={'source_document':app.activeDocument.name,'file_id':app.activeDocument.dataFile.id,
          'base_origin_m':xyz(frames['base_link']),'base_rpy_rad':rpy(frames['base_link']),
          'joint_edges':edges,'link_frames_m':frames,'component_frames_m':component_frames,'mesh_offsets_m':offsets}
    (ROOT/'cad/exports/fusion_kinematics.json').write_text(json.dumps(snap,indent=2),encoding='utf-8')
    manifest=json.loads((ROOT/'cad/exports/assembly_manifest.json').read_text())
    manifest['config']=cfg
    manifest['transforms_mm']={name:[[v*1000 if j==3 and i<3 else v for j,v in enumerate(row)] for i,row in enumerate(tf)] for name,tf in frames.items()}
    manifest['component_body_counts']={name:o.component.bRepBodies.count for name,o in occs.items()}
    manifest['fusion_joint_count']=len(active)
    manifest['body_materials']=[{'link':name,'body':b.name,'color':b.appearance.name.replace('Gamelanku ',''),
        'rgba':manifest['colors'][b.appearance.name.replace('Gamelanku ','')]} for name,o in occs.items() for b in o.component.bRepBodies]
    (ROOT/'cad/exports/assembly_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print(f'Captured active Fusion assembly: {len(frames)} links, {len(revolute)} revolute joints')
    return snap
