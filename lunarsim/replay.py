"""Build a standalone local review of a run with synchronized sensor views."""
import argparse
import base64
from io import BytesIO
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

PALETTE=np.array([[8,13,18],[151,155,146],[255,166,71],[115,146,255],[16,208,199],
                  [252,213,105],[186,132,255],[77,89,102],[255,255,255]],dtype='uint8')


def encode(im,lossless=False):
    b=BytesIO()
    im.save(b,format='PNG' if lossless else 'JPEG',quality=88)
    return base64.b64encode(b.getvalue()).decode()


def map_image(z,initial,pose,polys,delta=False):
    y,x=np.gradient(z,.01)
    shade=np.clip((.86-x*.63-y*.58)/np.sqrt(1+x*x+y*y),.22,1.4)
    if delta:
        v=np.clip((z-initial)*15,-1,1)[:,:,None]
        rgb=[30,41,53]+np.maximum(v,0)*[219,127,35]+np.minimum(v,0)*[12,-174,-145]
    else:
        rgb=shade[:,:,None]*[156,158,151]
    im=Image.fromarray(np.clip(rgb[::-1],0,255).astype('uint8'))
    draw=ImageDraw.Draw(im)
    draw.rectangle((318,234,370,500),fill='#425364')
    for poly in polys:
        draw.polygon(poly,fill='#986b40',outline='#ffb455')
    x,y,a=pose
    def rect(u,v,l,w,color):
        pts=[]
        for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]:
            p,q=u+i*l/2,v+j*w/2
            pts.append((100*(x+p*np.cos(a)-q*np.sin(a)),500-100*(y+p*np.sin(a)+q*np.cos(a))))
        draw.polygon(pts,fill=color,outline='#b6c4cf')
    for side in (-1,1): rect(0,side*.316,.86,.11,'#14202b')
    rect(-.12,0,.95,.48,'#314458')
    rect(.5,0,.32,.28,'#ec9152')
    rect(.29,0,.07,.46,'#eaeff4')
    return im


def build(out):
    from scipy.spatial import ConvexHull
    info=json.loads((out/'run.json').read_text())
    raw=np.load(out/'raw.npz')
    p,ptr,cls=raw['truth_xyz'],raw['scan_ptr'],raw['semantic']
    stats=np.loadtxt(out/'physics.csv',delimiter=',')
    initial=np.fromfile(out/'env/heightfield.f32','<f4').reshape(501,689)
    polys=[]
    for path in (out/'env').glob('*.obj'):
        v=np.array([line.split()[1:3] for line in path.read_text().splitlines() if line.startswith('v ')],float)
        polys.append([(100*x,500-100*y) for x,y in v[ConvexHull(v).vertices]])
    frames=[]
    for i in info['frames']:
        if i%10 and i!=info['frames'][-1]: continue
        z=np.fromfile(out/'dump'/f'z_{50*i}.f32','<f4').reshape(initial.shape)
        frame=out/'frames'/f'{i:06d}'
        data=np.load(frame.with_suffix('.npz'))
        cloud=Image.new('RGB',(689,501),'#0d1520')
        draw=ImageDraw.Draw(cloud)
        sl=slice(ptr[i],ptr[i+1])
        for (x,y,h),c in zip(p[sl],cls[sl]):
            if c==8 or h>1.4: continue
            u,v=round(100*x),round(500-100*y)
            draw.rectangle((u,v,u+1,v+1),fill=tuple(PALETTE[c]))
        depth=np.clip(data['depth']/6,0,1)
        depth=np.stack([1-depth,1-np.abs(depth-.48)*1.7,depth],axis=-1)
        frames.append(dict(time=i/20,kg=round(stats[i,4],2),points=int(ptr[i+1]-ptr[i]),
            low=round(float((z-initial).min()*1000)),high=round(float((z-initial).max()*1000)),
            rgb=encode(Image.open(frame.with_suffix('.png'))),
            mask=encode(Image.fromarray(PALETTE[data['semantic']]),True),
            depth=encode(Image.fromarray((depth*255).astype('uint8'))),
            cloud=encode(cloud,True),terrain=encode(map_image(z,initial,stats[i,1:4],polys)),
            change=encode(map_image(z,initial,stats[i,1:4],polys,True))))
        for angle in ['overhead','chase']:
            path=frame.with_name(frame.name+'_'+angle+'.jpg')
            if path.exists():
                frames[-1][angle]=base64.b64encode(path.read_bytes()).decode()
        if len(stats[i])>=12:
            frames[-1]['drive']=f'{stats[i,11]:+.2f} m/s   ·   Nose {np.degrees(stats[i,9]):+.1f}°   ·   Roll {np.degrees(stats[i,10]):+.1f}°'
    html=Path(__file__).with_name('viewer.html').read_text()
    (out/'replay.html').write_text(html.replace('/*DATA*/',json.dumps(frames)).replace('SEED_ID',str(info['seed'])))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    build(ap.parse_args().run)
