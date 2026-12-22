"""Generate a slow, repeatable visual tapping demo from the exported URDF.

SciPy is used only for offline pose generation. Fusion/ROS replay needs no SciPy.
The motion uses the estimated CAD geometry and is not a hardware trajectory.
"""
from pathlib import Path
import json
import math
import sys
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares

ROOT=Path(__file__).resolve().parents[2]
PKG=ROOT/'ros2/gamelanku_description'
sys.path.insert(0,str(PKG/'scripts'))
from motion_common import sample_motion

def origin_tf(el):
    xyz=np.fromstring(el.get('xyz','0 0 0'),sep=' ')
    r,p,y=np.fromstring(el.get('rpy','0 0 0'),sep=' ')
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    tf=np.eye(4)
    tf[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
               [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    tf[:3,3]=xyz
    return tf

def rotation(axis,angle):
    a=np.asarray(axis); x,y,z=a
    cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    tf=np.eye(4); tf[:3,:3]=np.eye(3)*math.cos(angle)+(1-math.cos(angle))*np.outer(a,a)+math.sin(angle)*cross
    return tf

class Robot:
    def __init__(self,filename):
        self.xml=ET.parse(filename).getroot()
        self.joints={j.get('name'):j for j in self.xml.findall('joint')}
        self.root=origin_tf(self.joints['world_to_base'].find('origin'))
        self.cfg=json.loads((ROOT/'cad/model_config.json').read_text())
    def fk(self,arm,q):
        tf=self.root.copy(); frames={}
        for suffix,a in zip(self.cfg['joint_names'],q):
            j=self.joints[arm+'_'+suffix]
            axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
            tf=tf@origin_tf(j.find('origin'))@rotation(axis,a)
            frames[j.find('child').get('link')]=tf.copy()
        visual=self.xml.find(f"link[@name='{arm}_tool_link']/visual/origin")
        return tf@origin_tf(visual),frames

def head_contact(tf):
    """Lowest point of the turned wooden head, not the nominal tip frame.
    The profile is the same six axial stations as build_fusion.py.
    """
    r=tf[:3,:3]; n=math.hypot(r[2,1],r[2,2])
    stations=[(-.042,.007),(-.032,.013),(-.015,.014),(0,.014),(.015,.014),(.032,.013),(.042,.007)]
    candidates=[]
    for x,radius in stations:
        p=np.array([x,-radius*r[2,1]/max(n,1e-9),-.136-radius*r[2,2]/max(n,1e-9),1])
        candidates.append((tf@p)[:3])
    zmin=min(p[2] for p in candidates)
    # Average a flat bottom's equal-height points so the contact is centered.
    return np.mean([p for p in candidates if abs(p[2]-zmin)<1e-7],axis=0)

def solve(robot,arm,target,seed):
    limits=robot.cfg['joint_limits_visualization_rad']
    bounds=([v[0]+.015 for v in limits],[v[1]-.015 for v in limits])
    def residual(q):
        tf,_=robot.fk(arm,q)
        # Horizontal long axis of mallet head avoids an edge digging into a key.
        return np.r_[(head_contact(tf)-target)*1000,tf[2,0]*.2,(q-np.asarray(seed))*.005]
    seeds=[seed,[-.5 if arm=='left' else .5,.2,0,0],[-.4 if arm=='left' else .4,.5,-.3,.3]]
    fits=[least_squares(residual,np.clip(s,bounds[0],bounds[1]),bounds=bounds,xtol=1e-11,ftol=1e-11,gtol=1e-10,max_nfev=700) for s in seeds]
    result=min(fits,key=lambda f:np.linalg.norm(f.fun))
    tf,_=robot.fk(arm,result.x)
    error=float(np.linalg.norm(head_contact(tf)-target))
    assert error<.0015,(arm,target,error,result.x)
    return result.x.tolist(),error

def solve_hammer(robot,arm,target,seed):
    """Fit contact with a bent elbow and 50-degree handle inclination.

    The stroke is then an actual wrist rotation about a stationary pivot;
    Cartesian IK is not rerun independently for raised/contact poses.
    """
    limits=robot.cfg['joint_limits_visualization_rad']
    lo=np.array([v[0]+.015 for v in limits]);hi=np.array([v[1]-.015 for v in limits])
    lo[2]=.15
    if arm=='left':hi[0]=-.05
    else:lo[0]=.05
    # Leave angular room for a 0.6 radian backswing at the wrist.
    lo[3]+=.60
    def residual(q):
        tf,_=robot.fk(arm,q)
        return np.r_[(head_contact(tf)-target)*1000,(tf[2,2]-math.cos(math.radians(50)))*100]
    signed=-1 if arm=='left' else 1
    seeds=[seed,[signed*1.1,.16,.85,-.55],[signed*.95,.34,.55,-.35],[signed*1.3,.2,1.15,-.8]]
    fits=[least_squares(residual,np.clip(s,lo,hi),bounds=(lo,hi),max_nfev=600,
                       xtol=1e-11,ftol=1e-11,gtol=1e-11) for s in seeds]
    valid=[f for f in fits if np.linalg.norm(f.fun)<.1]
    assert valid,(arm,target,'No hammer contact pose')
    q=min(valid,key=lambda f:np.linalg.norm(f.x-np.asarray(seed))).x
    back=q.copy();back[3]-=.60
    rebound=q.copy();rebound[3]-=.30
    heights=[head_contact(robot.fk(arm,q+np.array([0,0,0,-.6*u]))[0])[2] for u in np.linspace(0,1,60)]
    assert min(heights)>=target[2]-.0001
    assert heights[-1]-heights[0]>.055,'Backswing must visibly lift the head'
    error=float(np.linalg.norm(head_contact(robot.fk(arm,q)[0])-target))
    return {'contact':q.tolist(),'back':back.tolist(),'hover':rebound.tolist(),'retract':rebound.tolist()},error

def run():
    robot=Robot(PKG/'urdf/gamelanku.urdf'); cfg=robot.cfg
    order=[a+'_'+n for a in ['left','right'] for n in cfg['joint_names']]
    neutral=[0.0]*8
    poses={}; errors=[]
    # Numbers are physical bar indices along the instrument, not pitch names.
    for arm,bars in [('right',[1,2,3,4]),('left',[7,6,5])]:
        seed=cfg['ready_pose_visual_only'][arm]
        for bar in bars:
            top=(cfg['saron']['location_mm'][2]+cfg['saron'].get('riser_offset_mm',0)+cfg['saron']['bar_top_mm'])*.001
            seed=[(-1 if arm=='left' else 1)*1.1,.16,.85,-.55] if not errors or arm=='left' and bar==7 else seed
            poses[(arm,bar)],error=solve_hammer(robot,arm,np.array([.140,(bar-4)*.034,top+.001]),seed)
            errors.append(error);seed=poses[(arm,bar)]['contact']
    current=neutral.copy(); frames=[{'time_s':0.0,'positions':current.copy(),'label':'photo rest'}]
    lifts={}
    for arm in ['left','right']:
        lifts[arm],_=solve(robot,arm,np.array([0,.170 if arm=='left' else -.170,.270]),cfg['ready_pose_visual_only'][arm])
    def add(duration,label,left=None,right=None,interpolation='quintic'):
        nonlocal current
        if left is not None:current[:4]=left
        if right is not None:current[4:]=right
        frames.append({'time_s':round(frames[-1]['time_s']+duration,4),'positions':current.copy(),
                       'label':label,'interpolation':interpolation})
    add(2.2,'lift clear of instrument',left=lifts['left'],right=lifts['right'])
    add(1.8,'move above outer bars',left=poses[('left',7)]['hover'],right=poses[('right',1)]['hover'])
    add(.5,'hover')
    for bar in [1,7,2,6,3,5,4]:
        if bar==4:add(.75,'park left clear of center',left=poses[('left',7)]['hover'])
        arm='right' if bar<=4 else 'left'; p=poses[(arm,bar)]
        add(.55,f'{arm} align bar {bar}',**{arm:p['hover']})
        add(.55,f'{arm} hammer lift bar {bar}',**{arm:p['back']})
        add(.52,f'{arm} hammer strike bar {bar}',interpolation='hammer_down',**{arm:p['contact']})
        add(.26,f'{arm} hammer rebound bar {bar}',interpolation='hammer_rebound',**{arm:p['retract']})
        add(.10,'hover')
    add(.7,'park both at outer bars',left=poses[('left',7)]['hover'],right=poses[('right',1)]['hover'])
    add(1.8,'withdraw clear of instrument',left=lifts['left'],right=lifts['right'])
    add(2.2,'return to photo rest',left=neutral[:4],right=neutral[4:])
    add(.6,'rest')
    clip={'name':'Gamelanku wrist-driven hammer stroke demo','version':2,'motion_style':'hammer',
          'source_document':cfg['name'],'joint_names':order,'units':'radians, seconds',
          'interpolation':'quintic positioning; accelerating wrist downswing; immediate decelerating rebound at impact',
          'hammer':{'wrist_backswing_rad':.6,'wrist_rebound_rad':.3,'handle_contact_inclination_deg':50,
                    'stationary_proximal_joints_during_stroke':True},
          'hardware_control':False,'duration_s':frames[-1]['time_s'],'keyframes':frames,
          'bar_order':[1,7,2,6,3,5,4],
          'zones':{'right':[1,2,3,4],'left':[5,6,7]},
          'notes':'Visual demo using estimated CAD dimensions. Contact target has 1 mm clearance. No physical calibration or collision certification.'}
    # Check analytic speed extrema of each quintic transition.
    max_speed=0
    for a,b in zip(frames,frames[1:]):
        dt=b['time_s']-a['time_s']
        factor=2 if b.get('interpolation') in ['hammer_down','hammer_rebound'] else 1.875
        max_speed=max(max_speed,max(factor*abs(x-y)/dt for x,y in zip(a['positions'],b['positions'])))
    assert max_speed<2.5,('Visual demo unexpectedly fast',max_speed)
    floor=1.0
    for t in np.linspace(0,clip['duration_s'],500):
        q,_=sample_motion(clip,float(t))
        for arm,values in [('left',q[:4]),('right',q[4:])]:
            tf,_=robot.fk(arm,values); contact=head_contact(tf); floor=min(floor,float(contact[2]))
            assert contact[2]>.015,(t,arm,'head intersects base/floor',contact)
    (PKG/'config/demo_motion.json').write_text(json.dumps(clip,indent=2),encoding='utf-8')
    (ROOT/'cad/motion/demo_motion.json').write_text(json.dumps(clip,indent=2),encoding='utf-8')
    report={'duration_s':clip['duration_s'],'keyframes':len(frames),'max_ik_contact_error_m':max(errors),
            'max_analytic_speed_rad_s':max_speed,'lowest_head_world_z_m':floor,'passed':True}
    (ROOT/'cad/motion/planning_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))

if __name__=='__main__':run()
