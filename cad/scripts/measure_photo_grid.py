"""Create traceable photo grids, using known servo faces as scale references.

This is approximate single-plane photogrammetry, not a metrology result.
Dependencies: numpy, Pillow. Run from any working directory.
"""
from pathlib import Path
import json
import math
import numpy as np
from PIL import Image, ImageOps, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'cad' / 'reference'
OUT.mkdir(parents=True, exist_ok=True)

def homography(src, dst):
    rows, values = [], []
    for (x, y), (u, v) in zip(src, dst):
        rows.extend([[x,y,1,0,0,0,-u*x,-u*y], [0,0,0,x,y,1,-v*x,-v*y]])
        values.extend([u,v])
    return np.append(np.linalg.solve(np.asarray(rows), np.asarray(values)), 1).reshape(3,3)

def project(h, point):
    p = h @ np.array([point[0], point[1], 1.0])
    return tuple((p[:2] / p[2]).tolist())

def font(size):
    path = Path('C:/Windows/Fonts/arial.ttf')
    return ImageFont.truetype(str(path),size) if path.exists() else ImageFont.load_default()

cases = [
    dict(name='upper_link', photo='20261209_105225.jpg', size=[1200,676],
         servo='MX-64', face_mm=[61.1,40.2],
         corners_px=[[425,244],[632,260],[622,391],[420,378]],
         points_px=[[464,322],[1045,337]],
         labels=['elbow horn','shoulder axis (estimated at open end)'],
         note='MX-64 broad face; distal pivot is inferred from bracket termination.'),
    dict(name='forearm_link', photo='20261209_105250.jpg', size=[1200,676],
         servo='MX-28', face_mm=[50.6,35.6],
         corners_px=[[690,312],[793,315],[791,377],[690,374]],
         points_px=[[280,325],[714,342]],
         labels=['elbow axis (fork)','wrist axis (side horn)'],
         note='MX-28 front face is partly obscured by clamp. Upper-left boundary inferred; bracket/reference have a depth offset. Lower confidence.'),
]
evidence=[]
for c in cases:
    im=ImageOps.exif_transpose(Image.open(ROOT/'foto'/c['photo'])).convert('RGB')
    im=im.resize(tuple(c['size']),Image.Resampling.LANCZOS)
    w,h=c['face_mm']
    to_mm=homography(c['corners_px'],[[0,0],[w,0],[w,h],[0,h]])
    to_px=np.linalg.inv(to_mm)
    layer=Image.new('RGBA',im.size,(0,0,0,0)); d=ImageDraw.Draw(layer)
    # Grid is projected into the approximate plane of the reference servo face.
    for x in range(-300,501,10):
        a,b=project(to_px,(x,-100)),project(to_px,(x,160))
        d.line([a,b],fill=(70,220,245,115 if x%50 else 210),width=1 if x%50 else 2)
    for y in range(-100,161,10):
        a,b=project(to_px,(-300,y)),project(to_px,(500,y))
        d.line([a,b],fill=(70,220,245,115 if y%50 else 210),width=1 if y%50 else 2)
    d.line(c['corners_px']+[c['corners_px'][0]],fill=(255,209,67,255),width=4)
    a,b=c['points_px']; ma,mb=project(to_mm,a),project(to_mm,b)
    distance=math.dist(ma,mb)
    d.line([a,b],fill=(255,89,83,255),width=4)
    for p,label in zip([a,b],c['labels']):
        x,y=p; d.ellipse((x-7,y-7,x+7,y+7),fill=(255,89,83,255))
        d.text((x-20,y+18),label,font=font(17),fill='white',stroke_width=2,stroke_fill='black')
    d.rectangle((0,0,im.width,110),fill=(10,18,26,245))
    d.text((20,12),f"{c['name']} | {c['servo']} {w} x {h} mm reference",font=font(24),fill='white')
    d.text((20,46),f"Grid: 10 mm in reference plane | inferred span: {distance:.0f} mm",font=font(21),fill=(100,230,245,255))
    d.text((20,78),'APPROXIMATE: perspective, depth offset and hidden pivot introduce uncertainty.',font=font(17),fill=(255,209,67,255))
    Image.alpha_composite(im.convert('RGBA'),layer).convert('RGB').save(OUT/(c['name']+'_grid.jpg'),quality=94)
    c.update(homography_pixel_to_mm=to_mm.tolist(), measured_span_mm=round(distance,1),
             point_coordinates_mm=[ma,mb])
    evidence.append(c)
(OUT/'photo_measurements.json').write_text(json.dumps(evidence,indent=2),encoding='utf-8')
print(json.dumps([{k:c[k] for k in ['name','servo','measured_span_mm']} for c in evidence],indent=2))
