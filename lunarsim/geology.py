"""Watertight weathered rock meshes and a packed triangle bounding volume tree."""
from functools import lru_cache
import numpy as np
from scipy.spatial import ConvexHull


@lru_cache(maxsize=1)
def sphere():
    phi = (1 + np.sqrt(5)) / 2
    v = np.array([np.roll([0., i, j * phi], k)
                  for i in [-1, 1] for j in [-1, 1] for k in range(3)])
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    f = ConvexHull(v).simplices
    a, b, c = v[f].transpose(1, 0, 2)
    back = (np.cross(b-a, c-a) * a).sum(1) < 0
    f[back] = f[back, ::-1]
    for _ in range(5):
        edges = np.stack((f, np.roll(f, -1, axis=1)), axis=-1).reshape(-1, 2)
        pairs, ids = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True)
        mid = v[pairs].mean(1)
        d, e, g = ids.reshape(-1, 3).T + len(v)
        v = np.vstack([v, mid / np.linalg.norm(mid, axis=1, keepdims=True)])
        a, b, c = f.T
        f = np.vstack([np.c_[a,d,g], np.c_[d,b,e], np.c_[g,e,c], np.c_[d,e,g]])
    return v, f


def weather(vertices, rng, style):
    # Retain each coarse stone's fracture planes, round the joins and erode
    # inward at progressively finer scales. Radial sampling avoids UV seams.
    u, faces = sphere()
    center = vertices.mean(0)
    planes = ConvexHull(vertices - center).equations
    power = 7 if style == 'rounded' else 22
    inv = np.maximum(0, u @ planes[:, :3].T / -planes[:, 3])
    r = np.sum(inv**power, axis=1)**(-1/power)
    relief = np.zeros(len(u))
    for freq, amp in [(5,.053), (11,.027), (24,.012), (49,.005), (87,.0028)]:
        directions = rng.normal(size=(3, 8))
        directions /= np.linalg.norm(directions, axis=0)
        relief += amp * np.sin(freq * (u @ directions) + rng.uniform(0, 6.28, 8)).sum(1) / 2
    for _ in range(12):
        normal = rng.normal(size=3)
        distance = u @ (normal/np.linalg.norm(normal)) - rng.uniform(-.92,.92)
        relief -= rng.uniform(.012,.048) * np.exp(-(distance/rng.uniform(.023,.09))**2)
    p = u * (r*(1+relief))[:,None]
    p = (p-p.min(0))/np.ptp(p, axis=0)
    return vertices.min(0)+p*np.ptp(vertices,axis=0), faces


def tree(rocks):
    if not rocks:
        return np.zeros((1,8)), np.empty((0,19))
    chunks = []
    for i, (_, parts) in enumerate(rocks):
        for v, f in parts:
            a, b, c = v[f].transpose(1, 0, 2)
            normals = np.zeros_like(v)
            area = np.cross(b-a,c-a)
            for column in f.T:
                np.add.at(normals,column,area)
            normals /= np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-14)
            chunks.append(np.c_[a, b-a, c-a, np.full(len(f), 100+i),
                                normals[f].reshape(len(f),9)])
    return triangle_tree(np.vstack(chunks))


def triangle_tree(tris):
    a = tris[:,:3]
    b, c = a+tris[:,3:6], a+tris[:,6:9]
    lo = np.minimum(np.minimum(a,b),c)
    hi = np.maximum(np.maximum(a,b),c)
    center = (lo+hi)/2
    # Balanced binary heap. Vectorize partitioning across every node at a depth.
    levels = int(np.ceil(np.log2(len(tris)/8)))
    leaves = 2**levels
    size = int(np.ceil(len(tris)/leaves))
    ids = np.pad(np.arange(len(tris)), (0, leaves*size-len(tris)), mode='wrap')
    nodes = np.empty((2*leaves-1,8))
    for level in range(levels+1):
        count = 2**level
        group = ids.reshape(count,-1)
        nodes_here = nodes[count-1:2*count-1]
        nodes_here[:,:3] = lo[group].min(1)
        nodes_here[:,3:6] = hi[group].max(1)
        nodes_here[:,6:] = 0
        if count == leaves:
            nodes_here[:,6] = np.arange(leaves)*size
            nodes_here[:,7] = size
            break
        axis = np.argmax(nodes_here[:,3:6]-nodes_here[:,:3],axis=1)
        key = center[group,axis[:,None]]
        order = np.argpartition(key,group.shape[1]//2,axis=1)
        ids = np.take_along_axis(group,order,axis=1).ravel()
    return nodes, tris[ids]
