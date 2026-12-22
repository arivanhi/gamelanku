"""Exercise each Fusion joint, check shaft axis and downstream motion, restore.
No servo hardware is contacted. Run through Fusion MCP after the build.
"""
import adsk.core
import adsk.fusion
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
def run(_context: str):
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct); root=d.rootComponent
    result=[]
    for arm in ['left','right']:
        joint_names=['shoulder_swing_joint','shoulder_pitch_joint','elbow_pitch_joint','wrist_pitch_joint']
        child_names=['shoulder_mount_link','upper_arm_link','forearm_link','tool_link']
        for idx,(suffix,child_suffix) in enumerate(zip(joint_names,child_names)):
            name=arm+'_'+suffix; child_name=arm+'_'+child_suffix
            j=next(j for j in root.asBuiltJoints if j.name==name)
            before={o.component.name:list(o.transform2.asArray()) for o in root.occurrences}
            jm=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion); old=jm.rotationValue
            jm.rotationValue=old+.08; adsk.doEvents()
            after={o.component.name:list(o.transform2.asArray()) for o in root.occurrences}
            jm.rotationValue=old; adsk.doEvents()
            changed=[n for n in before if max(abs(x-y) for x,y in zip(before[n],after[n]))>1e-6]
            residual=max(max(abs(x-y) for x,y in zip(before[o.component.name],o.transform2.asArray())) for o in root.occurrences)
            a=after[child_name]; b=before[child_name]
            delta=[[sum(a[i*4+k]*b[l*4+k] for k in range(3)) for l in range(3)] for i in range(3)]
            axis=[(delta[2][1]-delta[1][2])/(2*math.sin(.08)),
                  (delta[0][2]-delta[2][0])/(2*math.sin(.08)),
                  (delta[1][0]-delta[0][1])/(2*math.sin(.08))]
            expected=[b[i*4+(0 if idx==0 else 1)] for i in range(3)]
            dot=sum(x*y for x,y in zip(axis,expected))
            expected_changed=[arm+'_'+n for n in child_names[idx:]]
            record={'joint':name,'axis_world_from_motion':axis,'expected_axis_world':expected,
                    'axis_dot':dot,'moved_links':changed,'expected_moved_links':expected_changed,
                    'restore_residual':residual}
            result.append(record)
            print(json.dumps(record))
            assert sorted(changed)==sorted(expected_changed),name+' moved incorrect links'
            assert abs(dot-1)<.01,name+' shaft axis/sign mismatch'
            assert residual<1e-5,name+' did not restore'
    report={'motion_test':result,'url':app.activeDocument.dataFile.fusionWebURL,'passed':True}
    (ROOT/'cad/exports/joint_motion_test.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print('PASS: eight joints, correct axes, downstream links and restored poses')
