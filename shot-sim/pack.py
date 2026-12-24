import pickle,numpy as np,json,gzip,struct,collections
D=pickle.load(open('tmp/fieldmesh.pkl','rb'))
B=collections.defaultdict(list)
def add(tag,color,p,size):
 p=np.round(p/size)*size
 p=p[np.linalg.norm(np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]),axis=1)>1e-6]
 B[(tag,color)].append(p)
for i,p in D.items():
 x,y,z=p.mean((0,1)); d=np.ptp(p,axis=(0,1))
 if abs(x)>72 or d.max()<2 or y<0:continue
 if 560<=i<=790:
  if d.max()<30:continue
  if d[1]>6:continue
  add('wall',0x37465d,p,.08)
 elif 265<=i<540 or i>=800:
  if len(p)>80000: continue
  glass=i in [388,399,414,484,535,536,845,863,870,950,966,968]
  target=i in [833,845,863,870,871,873,875]
  if y>28 and abs(z)>5 and abs(x)<25:
   color=0x9ecfe5 if glass else (0x2765eb if x<0 else 0xe54647)
  else:color=0x8795a7
  add(('target' if target else 'structure')+('Glass' if glass else ''),color,p,.025 if target else .09)
 elif y>1 and d.max()>9 and abs(x)>35:add('wall',0x4a6575,p,.12)
R=pickle.load(open('tmp/robotmesh.pkl','rb'))
for p,col,turret in R:
 rgb=np.clip(np.array(col)**.55*255,25,245).astype(int)
 add('turret' if turret else 'robot',int(rgb@[65536,256,1]),p,.106)
out=bytearray();meta=[]
for (tag,c),parts in B.items():
 p=np.vstack(parts);v=np.round(p.reshape(-1,3)*300).astype('<i2')
 if not len(v):continue
 _,ix,ind=np.unique(v.view('V6').ravel(),return_index=True,return_inverse=True)
 meta.append([tag,c,len(ix),len(ind)])
 out.extend(v[ix].tobytes());out.extend(ind.astype('<u4').tobytes())
print(len(out),collections.Counter({t:sum(n//3 for k,c,m,n in meta if k==t) for t,*_ in meta}))
open('shot-sim/cad.gz','wb').write(gzip.compress(out,5));json.dump(meta,open('shot-sim/parts.json','w'))
