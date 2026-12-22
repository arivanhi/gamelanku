"""Validate exported CAD/ROS assets without requiring a ROS installation."""
from pathlib import Path
import ast
import json
import math
import struct
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
PKG=ROOT/'ros2/gamelanku_description'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}

def transform(origin):
    xyz=np.array([float(v) for v in origin.get('xyz','0 0 0').split()])
    r,p,y=[float(v) for v in origin.get('rpy','0 0 0').split()]
    rx=np.array([[1,0,0],[0,math.cos(r),-math.sin(r)],[0,math.sin(r),math.cos(r)]])
    ry=np.array([[math.cos(p),0,math.sin(p)],[0,1,0],[-math.sin(p),0,math.cos(p)]])
    rz=np.array([[math.cos(y),-math.sin(y),0],[math.sin(y),math.cos(y),0],[0,0,1]])
    tf=np.eye(4); tf[:3,:3]=rz@ry@rx; tf[:3,3]=xyz
    return tf

def rotation(axis,angle):
    a=np.asarray(axis); x,y,z=a
    cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    tf=np.eye(4); tf[:3,:3]=np.eye(3)*math.cos(angle)+(1-math.cos(angle))*np.outer(a,a)+math.sin(angle)*cross
    return tf

def run():
    urdf=ET.parse(PKG/'urdf/gamelanku.urdf').getroot()
    manifest=json.loads((ROOT/'cad/exports/assembly_manifest.json').read_text(encoding='utf-8'))
    cfg=manifest['config']; links={l.get('name'):l for l in urdf.findall('link')}
    joints=urdf.findall('joint'); names=[j.get('name') for j in joints]
    assert len(set(names))==len(names)
    assert len([j for j in joints if j.get('type')=='revolute'])==8
    children=[j.find('child').get('link') for j in joints]
    assert len(children)==len(set(children))
    roots=set(links)-set(children); assert roots=={'world'}
    transforms={'world':np.eye(4)}; pending=list(joints)
    while pending:
        count=len(pending)
        for j in list(pending):
            parent=j.find('parent').get('link'); child=j.find('child').get('link')
            assert parent in links and child in links
            if parent in transforms:
                transforms[child]=transforms[parent]@transform(j.find('origin')); pending.remove(j)
        assert len(pending)<count,'Joint graph contains a cycle'
    assert set(transforms)==set(links)
    max_error=0
    for name,tf_mm in manifest['transforms_mm'].items():
        expected=np.asarray(tf_mm); expected[:3,3]*=.001
        error=float(np.max(np.abs(transforms[name]-expected))); max_error=max(error,max_error)
        assert error<1e-7,(name,error)
        assert abs(np.linalg.det(transforms[name][:3,:3])-1)<1e-8
    stats={}
    for link in urdf.findall('link'):
        for mesh in link.findall('./visual/geometry/mesh'):
            uri=mesh.get('filename'); assert uri.startswith('package://gamelanku_description/')
            path=PKG/uri.split('package://gamelanku_description/',1)[1]
            assert path.is_file()
            dae=ET.parse(path).getroot(); assert dae.find('c:asset/c:unit',NS).get('meter')=='1'
            points=[]; triangles=0
            ids={e.get('id') for e in dae.iter() if e.get('id')}
            for e in dae.iter():
                for attr in ['source','url','target']:
                    ref=e.get(attr,'')
                    if ref.startswith('#'): assert ref[1:] in ids,(path,ref)
            for g in dae.findall('c:library_geometries/c:geometry/c:mesh',NS):
                sources=g.findall('c:source',NS)
                verts=np.fromstring(sources[0].find('c:float_array',NS).text,sep=' ').reshape(-1,3)
                normals=np.fromstring(sources[1].find('c:float_array',NS).text,sep=' ').reshape(-1,3)
                assert verts.shape==normals.shape and np.isfinite(verts).all() and np.isfinite(normals).all()
                tri=g.find('c:triangles',NS); count=int(tri.get('count'))
                indices=np.fromstring(tri.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,2)
                assert len(indices)==count*3 and indices.min()>=0 and indices.max()<len(verts)
                points.append(verts); triangles+=count
            arr=np.vstack(points)
            stl=path.with_suffix('.stl').read_bytes(); n=struct.unpack_from('<I',stl,80)[0]
            assert n==triangles and len(stl)==84+50*n
            stl_points=[]
            for i in range(n):
                vals=struct.unpack_from('<12fH',stl,84+i*50)
                stl_points.extend([vals[3:6],vals[6:9],vals[9:12]])
            stl_arr=np.asarray(stl_points)*.001
            assert np.allclose(stl_arr.min(0),arr.min(0),atol=1e-6)
            assert np.allclose(stl_arr.max(0),arr.max(0),atol=1e-6)
            stats[link.get('name')]={'triangles':triangles,'bounds_m':[arr.min(0).tolist(),arr.max(0).tolist()]}
    ready={}
    for arm,qs in cfg['ready_pose_visual_only'].items():
        tf=transforms['base_link'].copy()
        for idx,(suffix,angle) in enumerate(zip(cfg['joint_names'],qs)):
            name=arm+'_'+suffix; j=next(j for j in joints if j.get('name')==name)
            limits=j.find('limit'); assert float(limits.get('lower'))<=angle<=float(limits.get('upper'))
            tf=tf@transform(j.find('origin'))@rotation([float(v) for v in j.find('axis').get('xyz').split()],angle)
        tip=tf@np.array([0,0,-cfg['mallet_tip_offset_mm']*.001,1])
        bar_top=(cfg['saron']['location_mm'][2]+cfg['saron'].get('riser_offset_mm',0)+cfg['saron']['bar_top_mm'])*.001
        ready[arm]={'tip_world_m':tip[:3].tolist(),'height_above_bar_m':float(tip[2]-bar_top)}
    for script in [*list((ROOT/'cad/scripts').glob('*.py')),*list((PKG/'launch').glob('*.py'))]:
        ast.parse(script.read_text(encoding='utf-8'))
    for filename in ['gamelanku_dual_arm_v3.f3d','gamelanku_dual_arm_v3.step','gamelanku_dual_arm_v3.png']:
        assert (ROOT/'cad/exports'/filename).stat().st_size>1000
    motion=json.loads((ROOT/'cad/exports/joint_motion_test.json').read_text(encoding='utf-8'))
    assert motion['passed'] and len(motion['motion_test'])==8
    report={'passed':True,'links':len(links),'revolute_joints':8,
            'visual_meshes':len(stats),'triangles':sum(s['triangles'] for s in stats.values()),
            'max_urdf_vs_fusion_transform_error':max_error,'mesh_stats':stats,'ready_pose':ready,
            'runtime_ros2_rviz_test':'not run; ROS2 unavailable on Windows host'}
    (ROOT/'cad/exports/validation_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k!='mesh_stats'},indent=2))

if __name__=='__main__': run()
