"""Package the native Fusion viewport frames into a looping preview."""
from pathlib import Path
import json
import math
import shutil
from PIL import Image
ROOT=Path(__file__).resolve().parents[2]
def run():
    clip=json.loads((ROOT/'cad/motion/demo_motion.json').read_text())
    paths=[ROOT/f'cad/motion/frames/frame_{i:05d}.png' for i in range(math.ceil(clip['duration_s']*10)+1)]
    with Image.open(paths[45]) as image:
        palette=image.convert('RGB').quantize(colors=192)
        image.save(ROOT/'cad/motion/gamelanku_motion_pose.png')
    frames=[]
    for path in paths:
        with Image.open(path) as im:
            frames.append(im.convert('RGB').quantize(palette=palette,dither=Image.Dither.NONE))
    out=ROOT/'cad/motion/gamelanku_motion.gif'
    frames[0].save(out,save_all=True,append_images=frames[1:],duration=100,loop=0,optimize=True,disposal=1)
    with Image.open(out) as result:assert result.n_frames>100
    if clip.get('motion_style')=='hammer':
        shutil.copyfile(out,ROOT/'cad/motion/gamelanku_hammer_motion.gif')
    print('Native Fusion motion GIF:',out,out.stat().st_size)
if __name__=='__main__':run()
