"""Run inside Autodesk Fusion via its MCP script executor.

Editable B-Rep reconstruction with one component per ROS link. All geometry
inputs below use millimeters; Fusion's internal coordinates use centimeters.
model_config.json is the reproducible source of estimated dimensions.
"""
import adsk.core
import adsk.fusion
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CFG = json.loads((ROOT/'cad/model_config.json').read_text(encoding='utf-8'))
COLORS = {
    'aluminum': (0.66,0.70,0.74,1), 'steel': (0.39,0.43,0.48,1),
    'black': (0.035,0.044,0.060,1), 'cap': (0.09,0.11,0.14,1),
    'white': (0.85,0.87,0.83,1), 'wood': (0.57,0.34,0.17,1),
    'lightwood': (0.74,0.55,0.32,1), 'brass': (0.70,0.52,0.21,1),
    'felt': (0.24,0.10,0.08,1), 'blue': (0.10,0.46,0.63,1)
}

def identity():
    return [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]

def multiply(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def translate(v):
    m=identity()
    for i in range(3): m[i][3]=v[i]
    return m

def rotate(axis,a):
    c,s=math.cos(a),math.sin(a)
    if axis=='z': return [[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]]
    if axis=='x': return [[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]]
    return [[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]]

def matrix(m):
    mat=adsk.core.Matrix3D.create()
    mat.setWithArray([m[i][j]/10 if j==3 and i<3 else m[i][j] for i in range(4) for j in range(4)])
    return mat

def point(v): return adsk.core.Point3D.create(*[x/10 for x in v])
def vector(v): return adsk.core.Vector3D.create(*v)

class Builder:
    def __init__(self,design):
        self.design=design; self.root=design.rootComponent
        self.tmp=adsk.fusion.TemporaryBRepManager.get()
        self.palette={}; self.records=[]; self.occ={}
        app=adsk.core.Application.get()
        lib=app.materialLibraries.itemByName('Fusion Appearance Library')
        template=lib.appearances.itemByName('ABS (White)')
        for name,color in COLORS.items():
            appn=design.appearances.itemByName('Gamelanku '+name)
            if appn is None: appn=design.appearances.addByCopy(template,'Gamelanku '+name)
            for pid in ['opaque_albedo','surface_albedo']:
                prop=adsk.core.ColorProperty.cast(appn.appearanceProperties.itemById(pid))
                if prop: prop.value=adsk.core.Color.create(*[int(c*255) for c in color[:3]],255)
            self.palette[name]=appn

    def component(self,name,tf):
        occ=self.root.occurrences.addNewComponent(matrix(tf))
        occ.component.name=name
        self.occ[name]=occ
        return occ.component

    def box(self,center,size,length=(1,0,0),width=(0,1,0)):
        bb=adsk.core.OrientedBoundingBox3D.create(point(center),vector(length),vector(width),*[s/10 for s in size])
        result=self.tmp.createBox(bb)
        assert result, 'Box creation failed'
        return result

    def cylinder(self,a,b,r,r2=None):
        result=self.tmp.createCylinderOrCone(point(a),r/10,point(b),(r if r2 is None else r2)/10)
        assert result, 'Cylinder creation failed'
        return result

    def cut(self,a,b):
        assert self.tmp.booleanOperation(a,b,adsk.fusion.BooleanTypes.DifferenceBooleanType)
        return a

    def union(self,a,b):
        assert self.tmp.booleanOperation(a,b,adsk.fusion.BooleanTypes.UnionBooleanType)
        return a

    def put(self,c,body,name,color):
        b=c.bRepBodies.add(body); assert b,name
        b.name=name; b.appearance=self.palette[color]
        self.records.append({'link':c.name,'body':name,'color':color,'rgba':COLORS[color]})
        return b

    def addbox(self,c,center,size,name,color='aluminum'):
        return self.put(c,self.box(center,size),name,color)

    def addcyl(self,c,a,b,r,name,color='steel',r2=None):
        return self.put(c,self.cylinder(a,b,r,r2),name,color)

    def transform_new_bodies(self,c,start,tf,prefix=''):
        bodies=[c.bRepBodies.item(i) for i in range(start,c.bRepBodies.count)]
        for body in bodies:
            temp=self.tmp.copy(body); self.tmp.transform(temp,matrix(tf))
            name=body.name; appearance=body.appearance; body.deleteMe()
            replacement=c.bRepBodies.add(temp); replacement.name=prefix+name; replacement.appearance=appearance

    def capsule_tool(self,x,y,z,width,height,depth):
        # Rounded window in the XZ plane, extruded along Y.
        r=width/2; travel=max(0,height-width)
        t=self.box((x,y,z),(width,depth,max(travel,0.1)))
        for zz in [z-travel/2,z+travel/2]:
            self.union(t,self.cylinder((x,y-depth/2,zz),(x,y+depth/2,zz),r))
        return t

    def screw_y(self,c,x,y,z,r=2.4):
        self.addcyl(c,(x,y,z),(x,y+1.6,z),r,'Fastener','steel')

    def horn(self,c,origin,r=14,axis='y',name='Output horn'):
        x,y,z=origin
        if axis=='x':
            h=self.cylinder((x,y,z),(x+3,y,z),r)
            self.cut(h,self.cylinder((x-1,y,z),(x+4,y,z),2.5))
            for k in range(8):
                a=k*math.pi/4; yy=y+r*.70*math.cos(a); zz=z+r*.70*math.sin(a)
                self.cut(h,self.cylinder((x-1,yy,zz),(x+4,yy,zz),1.2))
        elif axis=='z':
            h=self.cylinder((x,y,z),(x,y,z+3),r)
            self.cut(h,self.cylinder((x,y,z-1),(x,y,z+4),2.5))
            for k in range(8):
                a=k*math.pi/4; xx=x+r*.70*math.cos(a); yy=y+r*.70*math.sin(a)
                self.cut(h,self.cylinder((xx,yy,z-1),(xx,yy,z+4),1.2))
        else:
            h=self.cylinder((x,y,z),(x,y+3,z),r)
            self.cut(h,self.cylinder((x,y-1,z),(x,y+4,z),2.5))
            for k in range(8):
                a=k*math.pi/4; xx=x+r*.70*math.cos(a); zz=z+r*.70*math.sin(a)
                self.cut(h,self.cylinder((xx,y-1,zz),(xx,y+4,zz),1.2))
        self.put(c,h,name,'aluminum')

    def servo(self,c,model,origin,direction=-1,axis='y',number=1):
        w,h,d=CFG['servo_dimensions_mm'][model]
        # Local motor shaft is Y, long dimension Z. Shaft is close to one end.
        def remap(p):
            x,y,z=p
            if axis=='z': x,y,z=x,-z,y
            elif axis=='x': x,y,z=y,-x,z
            return (x+origin[0],y+origin[1],z+origin[2])
        def bx(center,size,label,color):
            body=self.box(center,size)
            if axis=='z':
                tf=adsk.core.Matrix3D.create()
                tf.setToRotation(math.pi/2,vector((1,0,0)),point((0,0,0)))
                self.tmp.transform(body,tf)
            elif axis=='x':
                tf=adsk.core.Matrix3D.create()
                tf.setToRotation(-math.pi/2,vector((0,0,1)),point((0,0,0)))
                self.tmp.transform(body,tf)
            tf=adsk.core.Matrix3D.create(); tf.translation=vector([v/10 for v in origin])
            self.tmp.transform(body,tf)
            self.put(c,body,f'S{number} {model} {label}',color)
        cz=direction*(h/2-12)
        bx((0,0,cz),(w,d,h-4),'housing','black')
        for yy in [-d/2+.8,d/2-.8]:
            bx((0,yy,cz),(w-1,1.6,h-1),'end cover','cap')
        # Output bearing collar remains on the stator; horn is on the next link.
        self.addcyl(c,remap((0,d/2,0)),remap((0,d/2+1.8,0)),w*.26,f'S{number} bearing','steel')
        for xx in [-w/2+3,w/2-3]:
            for zz in [cz-h/2+5,cz+h/2-5]:
                self.addcyl(c,remap((xx,d/2,zz)),remap((xx,d/2+1.5,zz)),1.8,f'S{number} case screw','steel')
        bx((0,-d/2-.8,cz+direction*(h*.27)),(9,2.4,5),'TTL connector','white')
        # Simplified cable routing along the side, not a flexible physical model.
        points=[(-w/2-2,-d/2,cz),(-w/2-5,-d/2-3,cz+20),(-w/2-4,-d/2-3,cz+36)]
        for a,b in zip(points,points[1:]):
            self.addcyl(c,remap(a),remap(b),1.1,f'S{number} cable','black')

    def rail_link(self,c,length,width=40,depth=50,style='round'):
        for y in [-depth/2,depth/2]:
            plate=self.box((0,y,-length/2),(width,3,length+22))
            if style=='round':
                for z in [-length*.27,-length*.73]:
                    self.cut(plate,self.capsule_tool(0,y,z,width-15,length*.35,5))
            else:
                # Long tapered-looking diagonal openings preserve the photo's X web.
                for z,sgn in [(-length*.30,1),(-length*.70,-1)]:
                    direction=(sgn*.11,0,1)
                    tool=self.box((sgn*2,y,z),(length*.34,5,width-24),length=direction,width=(0,1,0))
                    self.cut(plate,tool)
            for z in [0,-length]:
                self.cut(plate,self.cylinder((0,y-3,z),(0,y+3,z),3.0))
                for x in [-width/2+5,width/2-5]:
                    self.cut(plate,self.cylinder((x,y-3,z+6),(x,y+3,z+6),1.5))
            self.put(c,plate,'Slotted side plate','aluminum')
        for z in [-length*.5,-length+14]:
            self.addbox(c,(0,0,z),(width,depth,3),'Cross brace')

def run(_context: str):
    app=adsk.core.Application.get()
    existing=adsk.fusion.Design.cast(app.activeProduct)
    if app.activeDocument and app.activeDocument.name==CFG['name'] and existing and existing.rootComponent.occurrences.count==0:
        doc=app.activeDocument
    else:
        doc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    doc.name=CFG['name']
    design=adsk.fusion.Design.cast(app.activeProduct)
    design.designType=adsk.fusion.DesignTypes.DirectDesignType
    design.fusionUnitsManager.distanceDisplayUnits=adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    b=Builder(design); root=b.root
    root.attributes.add('gamelanku','model_config',json.dumps(CFG))
    q=CFG['display_pose_rad']; L1=CFG['upper_arm_length_mm']; L2=CFG['forearm_length_mm']
    tf_base=translate(CFG['base_location_mm'])
    tfs={'base_link':tf_base,
         'saron_link':multiply(translate(CFG['saron']['location_mm']),rotate('z',CFG['saron']['orientation_rpy_rad'][2]))}
    if CFG.get('saron_stand'):
        st=CFG['saron_stand'];tfs['saron_stand_link']=multiply(translate(st['location_mm']),rotate('z',st['orientation_rpy_rad'][2]))
    for arm,ac in CFG['arms'].items():
        tf_yaw=multiply(multiply(multiply(tf_base,translate(ac['mount_origin_mm'])),rotate('z',ac['mount_frame_rpy_rad'][2])),rotate('x',q[0]))
        tf_upper=multiply(multiply(tf_yaw,translate(CFG['shoulder_origin_in_yaw_mm'])),rotate('y',q[1]))
        tf_fore=multiply(multiply(multiply(tf_upper,translate([0,0,-L1])),rotate('z',ac['elbow_frame_rpy_rad'][2])),rotate('y',q[2]))
        tf_tool=multiply(multiply(tf_fore,translate([0,0,-L2])),rotate('y',q[3]))
        for link,tf in zip(['shoulder_mount_link','upper_arm_link','forearm_link','tool_link'],[tf_yaw,tf_upper,tf_fore,tf_tool]):
            tfs[arm+'_'+link]=tf
    comps={name:b.component(name,tf) for name,tf in tfs.items()}
    base=comps['base_link']; base_occ=b.occ['base_link']; base_occ.isGrounded=True
    plinth=b.box((0,0,6),(220,240,12))
    for side in [-1,1]:
        a=side*.22
        b.union(plinth,b.box((35,side*120,6),(280,210,12),length=(math.cos(a),math.sin(a),0),width=(-math.sin(a),math.cos(a),0)))
    b.put(base,plinth,'Winged dark plywood plinth','black')
    b.addcyl(base,(0,0,12),(0,0,18),CFG['base_disk_diameter_mm']/2,'Circular mounting plate','aluminum')
    for k in range(10):
        a=2*math.pi*k/10; x=101*math.cos(a); y=101*math.sin(a)
        b.addcyl(base,(x,y,18),(x,y,21),3.2,'Base bolt','steel')
    H=CFG['mast_height_mm']; W=CFG['mast_width_mm']; D=CFG['mast_depth_mm']
    mast_start=base.bRepBodies.count
    for yy in [-D/2,D/2]:
        plate=b.box((0,yy,(H+18)/2),(W,3,H-18))
        for zz,hh in [(115,150),(300,150),(480,130)]:
            b.cut(plate,b.capsule_tool(0,yy,zz,W-28,hh,6))
        for zz in range(45,560,55):
            for xx in [-W/2+7,W/2-7]:
                b.cut(plate,b.cylinder((xx,yy-4,zz),(xx,yy+4,zz),2.2))
        b.put(base,plate,'Windowed upright plate','aluminum')
    for zz in [25,205,390,H-3]:
        b.addbox(base,(0,0,zz),(W,D,3),'Mast bridge')
    for xx in [-W/2+6,W/2-6]:
        b.addbox(base,(xx,0,26),(12,75,5),'Foot bracket','steel')
    # The wide, windowed faces look forward (+X); arms are separated along Y.
    b.transform_new_bodies(base,mast_start,rotate('z',math.pi/2))
    b.addbox(base,(0,0,574),(72,180,7),'Dual shoulder mounting deck')
    for arm,ac in CFG['arms'].items():
        b.addbox(base,(0,ac['mount_origin_mm'][1],582.5),(50,50,11),'Upright servo support riser')
        # Stator of the first servo belongs to the fixed base. Rotate its native
        # geometry with the local yaw frame to match the two outer shoulders.
        start_count=base.bRepBodies.count
        b.servo(base,'MX-106',(0,0,0),direction=1,axis='x',number=1 if arm=='left' else 5)
        tf=multiply(translate(ac['mount_origin_mm']),rotate('z',ac['mount_frame_rpy_rad'][2]))
        b.transform_new_bodies(base,start_count,tf,arm+' ')
        yaw=comps[arm+'_shoulder_mount_link']
        b.horn(yaw,(24.8,0,0),r=15,axis='x',name='S1 upright shoulder output horn')
        b.addbox(yaw,(29,0,0),(4,55,58),'Upright shoulder horn flange')
        for yy in [-27,27]:
            side=b.box((70,yy,-5),(84,3,50))
            b.cut(side,b.box((70,yy,-5),(48,5,26)))
            b.put(yaw,side,'Shoulder offset C bracket','aluminum')
        b.addbox(yaw,(110,0,-20),(4,56,50),'Shoulder mounting web')
        b.servo(yaw,'MX-106',CFG['shoulder_origin_in_yaw_mm'],number=2 if arm=='left' else 6)
        upper=comps[arm+'_upper_arm_link']
        b.horn(upper,(0,25,0),r=14,name='S2 shoulder output horn')
        b.rail_link(upper,L1,width=42,depth=51,style='cross')
        start_count=upper.bRepBodies.count
        b.servo(upper,'MX-64',(0,0,0),direction=1,number=3 if arm=='left' else 7)
        b.transform_new_bodies(upper,start_count,multiply(translate([0,0,-L1]),rotate('z',ac['elbow_frame_rpy_rad'][2])))
        b.addbox(upper,(0,0,-L1+12),(48,48,3),'Elbow orthogonal mounting adaptor')
        fore=comps[arm+'_forearm_link']
        b.horn(fore,(0,23,0),r=14,name='S3 elbow output horn')
        b.rail_link(fore,L2,width=37,depth=43,style='round')
        b.servo(fore,'MX-28',(0,0,-L2),direction=1,number=4 if arm=='left' else 8)
        tool=comps[arm+'_tool_link']
        b.horn(tool,(0,20,0),r=10.5,name='S4 wrist output horn')
        b.addbox(tool,(0,0,-10),(42,47,45),'Printed mallet clamp','cap')
        b.addbox(tool,(0,26,-10),(39,5,40),'Clamp cover','steel')
        for x in [-13,0,13]: b.screw_y(tool,x,29,-12,2.0)
        b.addcyl(tool,(0,0,34),(0,0,-130),8,'Wooden mallet handle','lightwood',r2=5.5)
        b.addcyl(tool,(0,0,-130),(0,0,-137),7,'Handle collar','wood')
        for xa,xb,ra,rb in [(-42,-32,7,13),(-32,-15,13,14),(-15,15,14,14),(15,32,14,13),(32,42,13,7)]:
            b.addcyl(tool,(xa,0,-136),(xb,0,-136),ra,'Turned wooden mallet head','lightwood',r2=rb)
        for x in [-27,-24,24,27]:
            b.addcyl(tool,(x-.35,0,-136),(x+.35,0,-136),13.3,'Mallet turned groove','wood')

    s=comps['saron_link']; ins=CFG['saron']
    bl=ins['body_length_mm']; bd=ins['body_depth_mm']
    for yy in [-bd/2+7,bd/2-7]:
        b.addbox(s,(0,yy,34),(bl,14,50),'Saron wooden resonator rail','wood')
        b.addbox(s,(0,yy,8),(bl-25,20,16),'Saron foot','wood')
    for xx in [-bl/2+10,bl/2-10]:
        b.addbox(s,(xx,0,32),(20,bd,44),'Saron end block','lightwood')
    for yy in [-32,32]:
        b.addcyl(s,(-135,yy,64),(135,yy,64),2.5,'Bar support cord','felt')
    for i in range(7):
        x=(i-3)*ins['bar_pitch_mm']; bar_length=117-i*5.5
        bar=b.box((x,0,ins['bar_top_mm']-1),(29,bar_length,2))
        for yy in [-bar_length*.28,bar_length*.28]:
            b.cut(bar,b.cylinder((x,yy,67),(x,yy,72),1.8))
        b.put(s,bar,f'Saron bar {i+1}','brass')

    if ins.get('riser_offset_mm'):b.transform_new_bodies(s,0,translate([0,0,ins['riser_offset_mm']]))
    if CFG.get('saron_stand'):
        st=comps['saron_stand_link']
        b.addbox(st,(0,0,116.5),(350,140,7),'Saron riser platform','steel')
        for x in [-151,151]:
            for y in [-47,47]:b.addbox(st,(x,y,56.5),(18,18,113),'Saron riser leg','steel')
        for y in [-47,47]:b.addbox(st,(0,y,18),(320,12,12),'Riser lower cross brace','steel')
    finalize(design)

def finalize(design):
    app=adsk.core.Application.get(); doc=app.activeDocument
    root=design.rootComponent
    occurrences={o.component.name:o for o in root.occurrences}
    comps={name:o.component for name,o in occurrences.items()}
    tfs={}
    for name,o in occurrences.items():
        arr=o.transform2.asArray()
        tfs[name]=[[arr[i*4+j]*10 if j==3 and i<3 else arr[i*4+j] for j in range(4)] for i in range(4)]
    q=CFG['display_pose_rad']
    # Create independent reference points before converting to a design with
    # history. Fusion supports as-built joints only in parametric designs.
    points=[]
    joint_specs=[]
    for arm in CFG['arms']:
        parents=['base_link',arm+'_shoulder_mount_link',arm+'_upper_arm_link',arm+'_forearm_link']
        children=[arm+'_'+link for link in ['shoulder_mount_link','upper_arm_link','forearm_link','tool_link']]
        for idx,(parent,child,jname) in enumerate(zip(parents,children,CFG['joint_names'])):
            joint_specs.append((parent,child,arm+'_'+jname,idx))
    if design.designType==adsk.fusion.DesignTypes.DirectDesignType:
        for parent,child,jname,idx in joint_specs:
            tf=tfs[child]; origin=[tf[i][3] for i in range(3)]
            cp_in=root.constructionPoints.createInput(); cp_in.setByPoint(point(origin))
            cp=root.constructionPoints.add(cp_in); cp.name=child+' joint reference'; cp.isLightBulbOn=False
            points.append(cp)
        design.designType=adsk.fusion.DesignTypes.ParametricDesignType
        root=design.rootComponent
    else:
        points=[next(p for p in root.constructionPoints if p.name==child+' joint reference')
                for parent,child,jname,idx in joint_specs]
    # As-built revolute joints keep the articulated components independent.
    for point_index,(parent,child,jname,idx) in enumerate(joint_specs):
        if any(j.name==jname for j in root.asBuiltJoints): continue
        # A circular horn edge supplies a stable joint frame whose Z axis is
        # the physical shaft axis. Point-only geometry defaults to world Z.
        horn=occurrences[child].component.bRepBodies.item(0)
        circles=[e for e in horn.edges if isinstance(e.geometry,adsk.core.Circle3D)]
        radius=max(e.geometry.radius for e in circles)
        axis_index=0 if idx==0 else 1
        edge=next(e for e in circles if abs(e.geometry.radius-radius)<1e-6 and e.geometry.normal.asArray()[axis_index]>.99)
        edge=edge.createForAssemblyContext(occurrences[child])
        geo=adsk.fusion.JointGeometry.createByCurve(edge,adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
        ji=root.asBuiltJoints.createInput(occurrences[child],occurrences[parent],geo)
        assert ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        joint=root.asBuiltJoints.add(ji); joint.name=jname
        joint.attributes.add('gamelanku','URDF_display_offset_rad',str(q[idx]))
    if not any(j.name=='saron_fixed_joint' for j in root.asBuiltJoints):
        ji=root.asBuiltJoints.createInput(occurrences['base_link'],occurrences['saron_link'],None)
        root.asBuiltJoints.add(ji).name='saron_fixed_joint'
    if 'saron_stand_link' in occurrences and not any(j.name=='saron_stand_fixed_joint' for j in root.asBuiltJoints):
        ji=root.asBuiltJoints.createInput(occurrences['saron_stand_link'],occurrences['base_link'],None)
        root.asBuiltJoints.add(ji).name='saron_stand_fixed_joint'
    root.isJointsFolderLightBulbOn=False
    root.isConstructionFolderLightBulbOn=False

    app.activeViewport.camera=app.activeViewport.camera
    cam=app.activeViewport.camera
    cam.isSmoothTransition=False
    cam.viewOrientation=adsk.core.ViewOrientations.IsoTopRightViewOrientation
    cam.isFitView=True
    app.activeViewport.camera=cam
    app.activeViewport.fit(); app.activeViewport.refresh()
    records=[]
    for name,c in comps.items():
        for body in c.bRepBodies:
            color=body.appearance.name.replace('Gamelanku ','')
            records.append({'link':name,'body':body.name,'color':color,'rgba':COLORS[color]})
    manifest={'config':CFG,'colors':COLORS,'body_materials':records,'transforms_mm':tfs,
              'component_body_counts':{name:c.bRepBodies.count for name,c in comps.items()},
              'fusion_joint_count':root.asBuiltJoints.count}
    (ROOT/'cad/exports/assembly_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    projects=app.data.dataProjects
    project=next(p for p in projects if p.name.casefold()=='learn design')
    folder=next((f for f in project.rootFolder.dataFolders if f.name.casefold()=='gamelanku'),None)
    if folder is None: folder=project.rootFolder.dataFolders.add('gamelanku')
    if doc.isSaved:
        assert doc.save('Photo reconstruction, joint assembly finalized')
    else:
        assert doc.saveAs(CFG['name'],folder,'Two arms on central mast, 8 revolute DOF, 2x(MX106/MX106/MX64/MX28). Photo reconstruction with estimated dimensions for ROS2 visualization.','')
    print(json.dumps({'saved_to':'Learn Design/gamelanku','name':doc.name,
                      'components':manifest['component_body_counts'],
                      'joints':root.asBuiltJoints.count,'status':'geometry built and saved'},indent=2))
