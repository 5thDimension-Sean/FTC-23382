import sys
sys.path.insert(0,'tmp/step_lib')
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID,TopAbs_VERTEX,TopAbs_SHELL
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
import numpy as np,pickle
from pathlib import Path
import zipfile
Path('tmp').mkdir(exist_ok=True)
with zipfile.ZipFile(sys.argv[1] if len(sys.argv)>1 else Path.home()/'Downloads'/'field-cad-step.zip') as z:
 Path('tmp/field.step').write_bytes(z.read('field-cad-step.step'))
r=STEPControl_Reader();print(r.ReadFile('tmp/field.step'),flush=True);r.TransferRoots();s=r.OneShape()
def explore(a,b):
 e=TopExp_Explorer(a,b)
 while e.More():
  yield e.Current();e.Next()
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location
L=[]
for shell in explore(s,TopAbs_SHELL):
 v=np.array([BRep_Tool.Pnt_s(TopoDS.Vertex_s(b)).Coord() for b in explore(shell,TopAbs_VERTEX)])
 L.append(np.unique((v/25.4).round(4),axis=0))
assert len(L)==993, 'Expected the original BIOBUZZ assembly'
pickle.dump(L,open('tmp/geom.pkl','wb'))
BRepMesh_IncrementalMesh(s,0.7,False,0.48,True)
D={}
for i,a in enumerate(explore(s,TopAbs_SHELL)):
 v=L[i];x,y,z=v.mean(0)
 if abs(x)>73 or np.ptp(v,0).max()<1.2:continue
 P=[]
 for b in explore(a,TopAbs_FACE):
  loc=TopLoc_Location();m=BRep_Tool.Triangulation_s(TopoDS.Face_s(b),loc)
  if not m or not m.NbTriangles():continue
  tr=loc.Transformation()
  pts=np.array([m.Node(k+1).Transformed(tr).Coord() for k in range(m.NbNodes())])/25.4
  ind=np.array([m.Triangle(k+1).Get() for k in range(m.NbTriangles())])-1
  if b.Orientation()==TopAbs_REVERSED:ind=ind[:,::-1]
  P.append(pts[ind])
 if P:D[i]=np.vstack(P)
pickle.dump(D,open("tmp/fieldmesh.pkl","wb"));print(len(D),sum(map(len,D.values())))
