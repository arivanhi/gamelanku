"""Compare recorded native Fusion motion with URDF FK and validate the clip."""
import json
import math
import numpy as np
from plan_motion import Robot,head_contact,ROOT,PKG
from motion_common import sample_motion

def run():
    clip=json.loads((PKG/'config/demo_motion.json').read_text())
    robot=Robot(PKG/'urdf/gamelanku.urdf')
    rows=json.loads((ROOT/'cad/motion/fusion_samples_00000.json').read_text())
    assert len(rows)==math.ceil(clip['duration_s']*10)+1
    worst=0;worst_contact=0;rotation=0
    for row in rows:
        for arm,qs in [('left',row['positions'][:4]),('right',row['positions'][4:])]:
            expected,_=robot.fk(arm,qs)
            actual=np.array(row['transforms_cm'][arm+'_tool_link']).reshape(4,4);actual[:3,3]*=.01
            worst=max(worst,float(np.linalg.norm(expected[:3,3]-actual[:3,3])))
            # A flat cylindrical head has multiple equally low contact points;
            # tiny solver rotation changes can switch axial endpoints. Compare
            # the lowest surface height, not a non-unique contact point's XY.
            worst_contact=max(worst_contact,float(abs(head_contact(expected)[2]-head_contact(actual)[2])))
            rotation=max(rotation,float(np.max(np.abs(expected[:3,:3]-actual[:3,:3]))))
    assert worst<.002 and worst_contact<.003,(worst,worst_contact)
    top=(robot.cfg['saron']['location_mm'][2]+robot.cfg['saron'].get('riser_offset_mm',0)+robot.cfg['saron']['bar_top_mm'])*.001
    contacts=[];hammer_tests=[]
    for index,f in enumerate(clip['keyframes']):
        if 'hammer strike bar' not in f['label']:continue
        arm=f['label'].split()[0];bar=int(f['label'].split()[-1])
        tf,_=robot.fk(arm,f['positions'][:4] if arm=='left' else f['positions'][4:])
        p=head_contact(tf);target=np.array([.14,(bar-4)*.034,top+.001])
        assert np.linalg.norm(p-target)<.0015
        contacts.append({'arm':arm,'bar':bar,'head_contact_world_m':p.tolist()})
        offset=0 if arm=='left' else 4
        lifted=clip['keyframes'][index-1];rebound=clip['keyframes'][index+1]
        q_contact=f['positions'][offset:offset+4]
        q_lift=lifted['positions'][offset:offset+4]
        q_rebound=rebound['positions'][offset:offset+4]
        assert np.allclose(q_lift[:3],q_contact[:3],atol=1e-10)
        assert np.allclose(q_rebound[:3],q_contact[:3],atol=1e-10)
        lift_tf,_=robot.fk(arm,q_lift);rebound_tf,_=robot.fk(arm,q_rebound)
        assert np.linalg.norm(lift_tf[:3,3]-tf[:3,3])<1e-8,'Wrist pivot must stay stationary'
        rise=float(head_contact(lift_tf)[2]-p[2]);assert rise>.055
        before,v_before=sample_motion(clip,f['time_s']-1e-4)
        after,v_after=sample_motion(clip,f['time_s']+1e-4)
        before_z=head_contact(robot.fk(arm,before[offset:offset+4])[0])[2]
        after_z=head_contact(robot.fk(arm,after[offset:offset+4])[0])[2]
        assert before_z>p[2] and after_z>p[2]
        assert v_before[offset+3]>1 and v_after[offset+3]<-1,'Strike must reverse immediately into rebound'
        hammer_tests.append({'arm':arm,'bar':bar,'wrist_swing_deg':float(np.degrees(q_contact[3]-q_lift[3])),
                             'head_lift_m':rise,'proximal_joints_stationary':True,'immediate_rebound':True})
    assert len(contacts)==7
    clearance=1;max_speed=0
    for t in np.linspace(0,clip['duration_s'],1000):
        q,v=sample_motion(clip,float(t));max_speed=max(max_speed,max(abs(x) for x in v))
        for arm,qs in [('left',q[:4]),('right',q[4:])]:
            tf,_=robot.fk(arm,qs);p=head_contact(tf)
            if .075<p[0]<.205 and any(abs(p[1]-(i-4)*.034)<.0145 for i in range(1,8)):
                clearance=min(clearance,float(p[2]-top))
                assert p[2]>=top-.001,(t,arm,'bar plane penetration',p)
    report={'passed':True,'duration_s':clip['duration_s'],'keyframes':len(clip['keyframes']),
            'fusion_frames_compared':len(rows),'max_tool_origin_difference_m':worst,
            'max_head_lowest_z_difference_m':worst_contact,'max_rotation_matrix_difference':rotation,
            'sampled_max_speed_rad_s':max_speed,'sampled_min_bar_plane_clearance_m':clearance,
            'contacts':contacts,'hammer_strokes':hammer_tests,
            'scope':'visual kinematics; impact velocity reversal is an animation model, not a hardware trajectory'}
    (ROOT/'cad/motion/validation_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k not in ['contacts','hammer_strokes']},indent=2))

if __name__=='__main__':run()
