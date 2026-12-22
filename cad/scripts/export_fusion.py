"""Run inside Fusion after build_fusion.py. Export geometry in native link frames.

DAE vertices are meters, STL vertices are millimeters. Both come from Fusion's
B-Rep tessellator, not separately redrawn approximation meshes.
"""
import adsk.core
import adsk.fusion
from pathlib import Path
import json
import struct
import math
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
NS='http://www.collada.org/2005/11/COLLADASchema'
ET.register_namespace('',NS)
def tag(n): return '{'+NS+'}'+n
def el(parent,name,attrs=None,text=None):
    result=ET.SubElement(parent,tag(name),attrs or {})
    if text is not None: result.text=text
    return result
def numbers(vals): return ' '.join(f'{x:.8g}' for x in vals)

def write_dae(path,bodies,colors):
    root=ET.Element(tag('COLLADA'),{'version':'1.4.1'})
    asset=el(root,'asset'); contributor=el(asset,'contributor')
    el(contributor,'authoring_tool',text='Autodesk Fusion MCP / Gamelanku photo reconstruction')
    el(asset,'created',text='2026-12-10T00:00:00Z'); el(asset,'modified',text='2026-12-10T00:00:00Z')
    el(asset,'unit',{'name':'meter','meter':'1'}); el(asset,'up_axis',text='Z_UP')
    effects=el(root,'library_effects'); materials=el(root,'library_materials')
    for name,rgba in colors.items():
        ef=el(effects,'effect',{'id':name+'_fx'})
        profile=el(ef,'profile_COMMON'); technique=el(profile,'technique',{'sid':'common'})
        phong=el(technique,'phong'); ambient=el(phong,'ambient'); el(ambient,'color',text=numbers([c*.25 for c in rgba[:3]]+[1]))
        diffuse=el(phong,'diffuse'); el(diffuse,'color',text=numbers(rgba))
        spec=el(phong,'specular'); el(spec,'color',text='.18 .18 .18 1')
        shine=el(phong,'shininess'); el(shine,'float',text='24')
        material=el(materials,'material',{'id':name+'_mat','name':name})
        el(material,'instance_effect',{'url':'#'+name+'_fx'})
    geos=el(root,'library_geometries'); scenes=el(root,'library_visual_scenes')
    scene=el(scenes,'visual_scene',{'id':'Scene','name':'Scene'})
    for i,b in enumerate(bodies):
        gid=f'body_{i}'; geo=el(geos,'geometry',{'id':gid,'name':b['name']}); mesh=el(geo,'mesh')
        for label,values in [('positions',b['vertices_m']),('normals',b['normals'])]:
            sid=gid+'_'+label; source=el(mesh,'source',{'id':sid})
            el(source,'float_array',{'id':sid+'_array','count':str(len(values))},numbers(values))
            tc=el(source,'technique_common')
            acc=el(tc,'accessor',{'source':'#'+sid+'_array','count':str(len(values)//3),'stride':'3'})
            for axis in 'XYZ': el(acc,'param',{'name':axis,'type':'float'})
        vert=el(mesh,'vertices',{'id':gid+'_vertices'})
        el(vert,'input',{'semantic':'POSITION','source':'#'+gid+'_positions'})
        tri=el(mesh,'triangles',{'count':str(len(b['indices'])//3),'material':b['color']})
        el(tri,'input',{'semantic':'VERTEX','source':'#'+gid+'_vertices','offset':'0'})
        el(tri,'input',{'semantic':'NORMAL','source':'#'+gid+'_normals','offset':'1'})
        el(tri,'p',text=' '.join(f'{j} {j}' for j in b['indices']))
        node=el(scene,'node',{'id':gid+'_node','name':b['name'],'type':'NODE'})
        inst=el(node,'instance_geometry',{'url':'#'+gid})
        bm=el(inst,'bind_material'); tc=el(bm,'technique_common')
        el(tc,'instance_material',{'symbol':b['color'],'target':'#'+b['color']+'_mat'})
    el(el(root,'scene'),'instance_visual_scene',{'url':'#Scene'})
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)

def write_stl(path,bodies):
    count=sum(len(b['indices'])//3 for b in bodies)
    with open(path,'wb') as f:
        f.write(b'Gamelanku Fusion native link geometry; millimeters'.ljust(80,b' ')); f.write(struct.pack('<I',count))
        for b in bodies:
            verts=b['vertices_m']; ids=b['indices']
            for i in range(0,len(ids),3):
                ps=[[verts[ids[i+k]*3+j]*1000 for j in range(3)] for k in range(3)]
                u=[ps[1][j]-ps[0][j] for j in range(3)]; v=[ps[2][j]-ps[0][j] for j in range(3)]
                n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
                length=math.sqrt(sum(x*x for x in n)); n=[x/length if length else 0 for x in n]
                f.write(struct.pack('<12fH',*(n+ps[0]+ps[1]+ps[2]+[0])))

def run(_context: str):
    app=adsk.core.Application.get(); design=adsk.fusion.Design.cast(app.activeProduct)
    cfg=json.loads((ROOT/'cad/model_config.json').read_text(encoding='utf-8'))
    assert app.activeDocument.name==cfg['name'] or design.rootComponent.attributes.itemByName('gamelanku','model_config'),'Wrong active Fusion document'
    manifest=json.loads((ROOT/'cad/exports/assembly_manifest.json').read_text(encoding='utf-8'))
    out=ROOT/'ros2/gamelanku_description/meshes'; out.mkdir(parents=True,exist_ok=True)
    all_geometry={}; report={}
    for occ in design.rootComponent.occurrences:
        comp=occ.component; bodies=[]
        for body in comp.bRepBodies:
            calc=body.meshManager.createMeshCalculator()
            calc.surfaceTolerance=.02
            calc.maxNormalDeviation=0
            mesh=calc.calculate()
            color=body.appearance.name.replace('Gamelanku ','')
            bodies.append({'name':body.name,'color':color,
                           'vertices_m':[v*.01 for v in mesh.nodeCoordinatesAsDouble],
                           'normals':list(mesh.normalVectorsAsDouble),'indices':list(mesh.nodeIndices)})
        all_geometry[comp.name]=bodies
        write_dae(out/(comp.name+'.dae'),bodies,manifest['colors'])
        write_stl(out/(comp.name+'.stl'),bodies)
        report[comp.name]={'bodies':len(bodies),'triangles':sum(len(b['indices'])//3 for b in bodies)}
    (ROOT/'cad/exports/link_geometry.json').write_text(json.dumps(all_geometry,separators=(',',':')),encoding='utf-8')
    em=design.exportManager
    f3d=ROOT/'cad/exports/gamelanku_dual_arm_v3.f3d'
    step=ROOT/'cad/exports/gamelanku_dual_arm_v3.step'
    assert em.execute(em.createFusionArchiveExportOptions(str(f3d)))
    assert em.execute(em.createSTEPExportOptions(str(step)))
    app.activeViewport.fit(); app.activeViewport.refresh()
    assert app.activeViewport.saveAsImageFile(str(ROOT/'cad/exports/gamelanku_dual_arm_v3.png'),1600,1300)
    datafile=app.activeDocument.dataFile
    summary={'fusion_file_id':datafile.id,'fusion_folder':datafile.parentFolder.name,
             'document_name':app.activeDocument.name,'meshes':report,
             'total_triangles':sum(r['triangles'] for r in report.values()),
             'dae_units':'meters; URDF mesh scale 1 1 1','stl_units':'millimeters; use scale .001 .001 .001'}
    (ROOT/'cad/exports/export_report.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    print(json.dumps(summary,indent=2))
