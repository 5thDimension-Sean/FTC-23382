import json,struct,collections
from pathlib import Path
import sys
Path('tmp').mkdir(exist_ok=True)
f=open(sys.argv[1] if len(sys.argv)>1 else Path.home()/'Downloads'/'MAIN.glb','rb')
f.seek(12);n,t=struct.unpack('<II',f.read(8));g=json.loads(f.read(n));N=g['nodes'];M=g['meshes']
import numpy as np,mmap
off=f.tell()+8; mm=mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ)
T={}
def visit(i,A):
 x=N[i];T[i]=A=A@np.array(x.get('matrix',np.eye(4))).reshape(4,4).T
 for j in x.get('children',[]):visit(j,A)
visit(0,np.eye(4))
def group(i):
 if 'mesh' in N[i]:yield i
 for j in N[i].get('children',[]): yield from group(j)

import pickle
def buf(j):
 r=g['accessors'][j];v=g['bufferViews'][r['bufferView']]
 return np.frombuffer(mm,{5126:'<f4',5123:'<u2',5125:'<u4',5121:'u1'}[r['componentType']],r['count']*(3 if r['type']=='VEC3' else 1),off+v.get('byteOffset',0)+r.get('byteOffset',0))
cache={};robot=[]
for j in [*group(254),*group(666)]:
 if j in [272,288,736]:continue
 idx=N[j]['mesh']
 if idx not in cache:
  parts=M[idx]['primitives']
  boxes=[g['accessors'][p['attributes']['POSITION']] for p in parts]
  D=(np.max([b['max'] for b in boxes],0)-np.min([b['min'] for b in boxes],0))*1000
  cache[idx]=[]
  if D.max()<15 or sorted(D)[1]<6:continue
  col=collections.defaultdict(list)
  for p in parts:col[p.get('material',0)].append(p)
  for k,ps in col.items():
   V=[];I=[];base=0
   for p in ps:
    v=buf(p['attributes']['POSITION']).reshape(-1,3);V.append(v);I.append(buf(p['indices']).astype('i4')+base);base+=len(v)
   v=np.vstack(V)*1000;ind=np.concatenate(I).reshape(-1,3)
   for size in [1.3,2,3,4,6]:
    z=np.floor(v/size).astype('i8');key=z[:,0]*100000000+z[:,1]*10000+z[:,2]
    _,ix,inv=np.unique(key,return_index=True,return_inverse=True)
    tri=inv[ind];tri=tri[(tri[:,0]!=tri[:,1])&(tri[:,1]!=tri[:,2])&(tri[:,0]!=tri[:,2])]
    if len(tri)<5000:break
   if len(tri):cache[idx].append((v[ix][tri],g['materials'][k]['pbrMetallicRoughness'].get('baseColorFactor',[.35]*3)[:3]))
 for v,col in cache[idx]:
  p=(v@T[j][:3,:3].T+T[j][:3,3]*1000-[124.85,0,156.95])/25.4
  if np.max(abs(p))<24:robot.append((p,col,j<666))
print(len(robot),sum(len(p) for p,c,_ in robot));pickle.dump(robot,open('tmp/robotmesh.pkl','wb'))
