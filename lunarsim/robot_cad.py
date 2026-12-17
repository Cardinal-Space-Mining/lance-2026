"""Convert the team's LANCE 2026 COLLADA visuals into link-local ray geometry."""
from functools import lru_cache
from pathlib import Path
import os
import xml.etree.ElementTree as ET

import numpy as np

from arena import rotation
from geology import triangle_tree

HERE = Path(__file__).resolve().parent
MODEL = Path(os.environ.get("LUNARSIM_LANCE2", HERE.parent/"csm-sim/assets/gz/lance2"))
CACHE = HERE/'.cad-cache.npz'


def instances(node, parent):
    local = np.fromstring(node.findtext('matrix'), sep=' ').reshape(4,4)
    pose = parent @ local
    for part in node.findall('instance_geometry'):
        yield part.get('url')[1:], pose, {
            binding.get('symbol'): binding.get('target')[1:]
            for binding in part.iter('instance_material')}
    for child in node.findall('node'):
        yield from instances(child, pose)


def read_link(path, palette):
    root = ET.parse(path).getroot()
    for e in root.iter():
        e.tag = e.tag.split('}')[-1]
    if root.findtext('asset/up_axis')!='Z_UP' or float(root.find('asset/unit').get('meter'))!=1:
        raise ValueError('Expected the Z-up metre export of LANCE')
    colors = {e.get('id'):tuple(np.fromstring(e.findtext('.//diffuse/color'),sep=' ')[:3])
              for e in root.findall('library_effects/effect') if e.find('.//diffuse/color') is not None}
    materials = {m.get('id'):colors.get(m.find('instance_effect').get('url')[1:],(.5,.5,.5))
                 for m in root.findall('library_materials/material')}
    meshes = {m.get('id'):m.find('mesh') for m in root.findall('library_geometries/geometry')}
    chunks = []
    for node in root.findall('library_visual_scenes/visual_scene/node'):
        for name,pose,bindings in instances(node,np.eye(4)):
            mesh = meshes[name]
            src = mesh.find("vertices/input[@semantic='POSITION']").get('source')[1:]
            v = np.fromstring(mesh.findtext(f"source[@id='{src}']/float_array"),sep=' ').reshape(-1,3)
            v = v @ pose[:3,:3].T + pose[:3,3]
            # Cluster within each part to preserve separate plates and fasteners.
            grid = np.rint(v/.004).astype(np.int64)
            _,index = np.unique(grid @ [1,10000,100000000],return_inverse=True)
            index = index.ravel()
            v = np.column_stack([np.bincount(index,col) for col in v.T])/np.bincount(index)[:,None]
            for tri in mesh.findall('triangles'):
                stride = 1+max(int(k.get('offset')) for k in tri.findall('input'))
                col = int(tri.find("input[@semantic='VERTEX']").get('offset'))
                ids = np.fromstring(tri.findtext('p'),dtype=np.int32,sep=' ')[col::stride]
                f = index[ids].reshape(-1,3)
                f = f[(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,2]!=f[:,0])]
                if not len(f): continue
                color = materials.get(bindings.get(tri.get('material')),(.55,.55,.55))
                if color not in palette: palette.append(color)
                chunks.append(np.c_[v[f].reshape(-1,9), np.full(len(f),16+palette.index(color))])
    return np.vstack(chunks)


def convert():
    sdf = ET.parse(MODEL/'model.sdf').getroot()
    palette = []
    output = {}
    for key in ['base','hopper']:
        link = sdf.find(f"model/link[@name='{key}_link']")
        uri = link.findtext('visual/geometry/mesh/uri')
        path = MODEL/uri
        if path.stat().st_size<1024:
            raise ValueError(f'{path} is a placeholder. Fetch the csm-sim Git LFS files.')
        print(f'Preparing {path.name} for live rendering...',flush=True)
        faces = read_link(path,palette)
        verts = faces[:,:9].reshape(-1,3)
        print(key,len(faces),'triangles, bounds',verts.min(0),verts.max(0),flush=True)
        output[key] = faces.astype(np.float32)
        if key=='hopper':
            output['pivot'] = np.fromstring(link.findtext('pose'),sep=' ')
    if len(palette)>84: raise ValueError('Too many robot materials')
    output['colors'] = .025+.76*np.array(palette)**2.2
    temp = CACHE.with_suffix(f'.{os.getpid()}.npz')
    np.savez_compressed(temp,**output)
    temp.replace(CACHE)


@lru_cache(maxsize=1)
def model():
    if not CACHE.exists():
        if not (MODEL/'model.sdf').exists(): return None
        try:
            convert()
        except (OSError,ValueError,ET.ParseError) as exc:
            print(f'Cannot load LANCE visuals ({exc}). Using the procedural model.',flush=True)
            return None
    nodes,triangles = [],[]
    with np.load(CACHE) as data:
        for name in ['base','hopper']:
            faces = data[name].astype(float)
            a,b,c = faces[:,:9].reshape(-1,3,3).transpose(1,0,2)
            normal = np.cross(b-a,c-a)
            normal /= np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-15)
            tree,mesh = triangle_tree(np.c_[a,b-a,c-a,faces[:,9],np.tile(normal,3)])
            nodes.append(tree)
            triangles.append(mesh)
        return (np.vstack(nodes),np.vstack(triangles),len(nodes[0]),len(triangles[0]),
                data['pivot'],data['colors'])


def attach(scene):
    links = model()
    if links is None: return False
    nodes,tris,n,t,pivot,colors = links
    a = scene.a
    # The SDF pitch is the nominal position. Move about the y-axis within
    # the joint stops, with the raised position used for driving.
    angle = pivot[4] + np.clip((a.cut_depth+.0154)/.94,0.,.175) if a.cut_depth else pivot[4]
    R = a.R @ rotation(0,angle)
    # LANCE CAD's lowest cleat is 6.36 mm below its link origin. The
    # physics datum is the belt contact plane with 2 mm of shoe compliance.
    origin = a.base + a.R[:,2]*.00836
    transforms = np.vstack([[n,t,0],origin,a.R.T,origin+a.R@pivot[:3],R.T,colors])
    scene.cad = nodes,tris,transforms
    return True


if __name__=='__main__':
    convert()
