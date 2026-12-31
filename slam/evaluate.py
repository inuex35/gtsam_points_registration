from pathlib import Path
import sys
import numpy as np

cache, dataset = map(Path, sys.argv[1:])
def poses(rows):
    t = np.tile(np.eye(4), (len(rows),1,1))
    t[:,:3] = rows.reshape(-1,3,4)
    return t

line = next(s for s in (dataset/'sequences/07/calib.txt').read_text().splitlines() if s.startswith('Tr:'))
tr = poses(np.fromstring(line[3:],sep=' ')[None,:])[0]
gt = np.linalg.inv(tr) @ poses(np.loadtxt(dataset/'poses/07.txt')) @ tr
ref = gt[:,:3,3]
print('frames, length (m)',len(gt),np.linalg.norm(np.diff(ref,axis=0),axis=1).sum())
for stage in ('odom','between','registration','slam'):
    est = poses(np.loadtxt(stage+'.txt'))
    assert est.shape == gt.shape and np.isfinite(est).all()
    p = est[:,:3,3]
    err = np.linalg.norm(p-ref,axis=1)
    u,_,v = np.linalg.svd((p-p.mean(0)).T@(ref-ref.mean(0)))
    rot = u @ np.diag([1,1,np.linalg.det(u@v)]) @ v
    aligned = (p-p.mean(0))@rot+ref.mean(0)
    print(stage,'first-frame RMSE, final error, rigid ATE RMSE (m)',np.sqrt(np.mean(err**2)),err[-1],np.sqrt(np.mean(np.sum((aligned-ref)**2,axis=1))))
    np.savetxt(stage+'.xy',p[:,:2])
np.savetxt('gt.xy',ref[:,:2])
clouds=[]
for i,T in enumerate(est):
    xyz = np.fromfile(cache/f'{i:06}'/'points.bin',dtype='<f8').reshape(-1,4)
    points = xyz[np.linalg.norm(xyz[:,:3],axis=1)<40]@T[:3].T
    clouds.append(points.astype('f4'))
cloud = np.vstack(clouds)
_,idx = np.unique(np.floor(cloud/0.35).astype('i4'),axis=0,return_index=True)
cloud=cloud[idx]
print('map points',len(cloud))
with open('map.ply','wb') as f:
    f.write(f'ply\nformat binary_little_endian 1.0\nelement vertex {len(cloud)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n'.encode())
    cloud.astype('<f4').tofile(f)
