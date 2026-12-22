"""Generate ROS URDF and initial joint-state presets from model_config.json.
No ROS installation is required for generation. Meshes are exported by Fusion.
"""
from pathlib import Path
import json
import math
import shutil
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
PKG=ROOT/'ros2/gamelanku_description'
CFG=json.loads((ROOT/'cad/model_config.json').read_text(encoding='utf-8'))
def vec(v): return ' '.join(f'{x:.9g}' for x in v)
def mm(v): return [x*.001 for x in v]

def origin(parent,xyz=(0,0,0),rpy=(0,0,0)):
    ET.SubElement(parent,'origin',{'xyz':vec(xyz),'rpy':vec(rpy)})

def collision_box(link,xyz,size):
    co=ET.SubElement(link,'collision'); origin(co,mm(xyz))
    ET.SubElement(ET.SubElement(co,'geometry'),'box',{'size':vec(mm(size))})

def collision_cylinder(link,xyz,r,length):
    co=ET.SubElement(link,'collision'); origin(co,mm(xyz))
    ET.SubElement(ET.SubElement(co,'geometry'),'cylinder',{'radius':str(r*.001),'length':str(length*.001)})

def joint(robot,name,parent,child,xyz,rpy=(0,0,0),axis=None,limit=None):
    j=ET.SubElement(robot,'joint',{'name':name,'type':'revolute' if axis else 'fixed'})
    ET.SubElement(j,'parent',{'link':parent}); ET.SubElement(j,'child',{'link':child})
    origin(j,mm(xyz),rpy)
    if axis:
        ET.SubElement(j,'axis',{'xyz':vec(axis)})
        j.append(ET.Comment('Bounds and effort/velocity are visualization placeholders, not hardware limits.'))
        ET.SubElement(j,'limit',{'lower':str(limit[0]),'upper':str(limit[1]),'effort':'1','velocity':str(CFG.get('joint_velocity_visual_rad_s',2.5))})
    return j

def run(fusion_snapshot=None):
    robot=ET.Element('robot',{'name':'gamelanku_dual_arm'})
    robot.append(ET.Comment('Photo reconstruction: 2 arms x 4 DOF. Estimated lengths. Meters/radians.'))
    robot.append(ET.Comment('No inertias or hardware controller: RViz visualization only.'))
    ET.SubElement(robot,'link',{'name':'world'})
    names=['base_link','saron_link']
    if CFG.get('saron_stand'):names.append('saron_stand_link')
    for arm in CFG['arms']:
        names.extend(arm+'_'+n for n in ['shoulder_mount_link','upper_arm_link','forearm_link','tool_link'])
    for name in names:
        link=ET.SubElement(robot,'link',{'name':name})
        v=ET.SubElement(link,'visual'); origin(v)
        ET.SubElement(ET.SubElement(v,'geometry'),'mesh',{
            'filename':f'package://gamelanku_description/meshes/{name}.dae','scale':'1 1 1'})
        if name=='base_link':
            collision_cylinder(link,(0,0,9),115,18)
            collision_box(link,(0,0,294),(50,95,552))
        elif name=='saron_link': collision_box(link,(0,0,35+CFG['saron'].get('riser_offset_mm',0)),(350,140,70))
        elif name=='saron_stand_link': collision_box(link,(0,0,60),(350,140,120))
        elif name.endswith('_shoulder_mount_link'): collision_box(link,(55,0,5),(112,60,60))
        elif name.endswith('_upper_arm_link'):
            length=CFG['upper_arm_length_mm']; collision_box(link,(0,0,-length/2),(45,58,length+30))
        elif name.endswith('_forearm_link'):
            length=CFG['forearm_length_mm']; collision_box(link,(0,0,-length/2),(43,50,length+20))
        else:
            collision_cylinder(link,(0,0,-48),8,164)
            collision_box(link,(0,0,-136),(84,28,28))
    joint(robot,'world_to_base','world','base_link',CFG['base_location_mm'])
    for arm,ac in CFG['arms'].items():
        child_names=[arm+'_'+n for n in ['shoulder_mount_link','upper_arm_link','forearm_link','tool_link']]
        parents=['base_link']+child_names[:-1]
        offsets=[ac['mount_origin_mm'],CFG['shoulder_origin_in_yaw_mm'],[0,0,-CFG['upper_arm_length_mm']],[0,0,-CFG['forearm_length_mm']]]
        for idx,(suffix,parent,child,offset) in enumerate(zip(CFG['joint_names'],parents,child_names,offsets)):
            joint(robot,arm+'_'+suffix,parent,child,offset,
                  ac['mount_frame_rpy_rad'] if idx==0 else ac['elbow_frame_rpy_rad'] if idx==2 else (0,0,0),
                  CFG['joint_axes_provisional'][idx],CFG['joint_limits_visualization_rad'][idx])
        tip=arm+'_mallet_tip'; ET.SubElement(robot,'link',{'name':tip})
        joint(robot,arm+'_mallet_tip_fixed',arm+'_tool_link',tip,[0,0,-CFG['mallet_tip_offset_mm']])
    s=CFG['saron']; rel=[s['location_mm'][i]-CFG['base_location_mm'][i] for i in range(3)]
    joint(robot,'saron_fixed_joint','base_link','saron_link',rel,s['orientation_rpy_rad'])
    if CFG.get('saron_stand'):
        stand=CFG['saron_stand']; rel=[stand['location_mm'][i]-CFG['base_location_mm'][i] for i in range(3)]
        joint(robot,'saron_stand_fixed_joint','base_link','saron_stand_link',rel,stand['orientation_rpy_rad'])
    if fusion_snapshot:
        # Joint frames/axes come from the current Fusion assembly, not guessed
        # dimensions. Meshes retain their component frames via visual offsets.
        root_joint=robot.find("joint[@name='world_to_base']/origin")
        root_joint.set('xyz',vec(fusion_snapshot['base_origin_m']));root_joint.set('rpy',vec(fusion_snapshot['base_rpy_rad']))
        for edge in fusion_snapshot['joint_edges']:
            j=robot.find(f"joint[@name='{edge['name']}']")
            assert j is not None,edge['name']
            j.find('parent').set('link',edge['parent']);j.find('child').set('link',edge['child'])
            j.find('origin').set('xyz',vec(edge['origin_m']));j.find('origin').set('rpy',vec(edge['rpy_rad']))
            if edge['axis']:
                j.find('axis').set('xyz',vec(edge['axis']))
                j.find('limit').set('lower',str(edge['limits_rad'][0]));j.find('limit').set('upper',str(edge['limits_rad'][1]))
        for name,offset in fusion_snapshot['mesh_offsets_m'].items():
            link=robot.find(f"link[@name='{name}']")
            for element in [link.find('visual'),*link.findall('collision')]:
                org=element.find('origin');current=[float(v) for v in org.get('xyz').split()]
                org.set('xyz',vec([a+b for a,b in zip(current,offset)]))
            tip_joint=robot.find(f"joint[@name='{name.replace('_tool_link','_mallet_tip_fixed')}']") if name.endswith('_tool_link') else None
            if tip_joint is not None:
                current=[float(v) for v in tip_joint.find('origin').get('xyz').split()]
                tip_joint.find('origin').set('xyz',vec([a+b for a,b in zip(current,offset)]))
        (PKG/'config/fusion_kinematics.json').write_text(json.dumps(fusion_snapshot,indent=2),encoding='utf-8')
    ET.indent(robot,space='  ')
    ET.ElementTree(robot).write(PKG/'urdf/gamelanku.urdf',encoding='utf-8',xml_declaration=True)
    for preset,values in [('photo', {a:CFG['display_pose_rad'] for a in CFG['arms']}),('ready',CFG['ready_pose_visual_only'])]:
        lines=['/**:', '  ros__parameters:', '    rate: 30', '    use_smallest_joint_limits: true']
        for arm,qs in values.items():
            for name,value in zip(CFG['joint_names'],qs): lines.append(f'    zeros.{arm}_{name}: {float(value)}')
        (PKG/f'config/{preset}_pose.yaml').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    shutil.copyfile(ROOT/'cad/model_config.json',PKG/'config/model_dimensions.json')
    print('Generated dual-arm URDF, 8 independent revolute joints, photo and ready presets.')

if __name__=='__main__':
    import sys
    snapshot=json.loads((ROOT/'cad/exports/fusion_kinematics.json').read_text()) if '--from-fusion' in sys.argv else None
    run(snapshot)
