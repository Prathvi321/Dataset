import numpy as np
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Tool
from OCP.TopAbs import TopAbs_Orientation
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
def sample(s,d,a):
 BRepTools.Clean_s(s.wrapped)
 BRepMesh_IncrementalMesh(s.wrapped,d,False,a,False)
 v=[];f=[]
 for face in s.Faces():
  pos=TopLoc_Location(); tr=BRep_Tool.Triangulation_s(face.wrapped,pos)
  assert tr
  shift=len(v)-1;tra=pos.Transformation()
  v.extend(tr.Node(j+1).Transformed(tra).Coord() for j in range(tr.NbNodes()))
  rev=face.wrapped.Orientation()==TopAbs_Orientation.TopAbs_REVERSED
  for j in range(tr.NbTriangles()):
   x,y,z=tr.Triangle(j+1).Get()
   f.append((x+shift,z+shift,y+shift) if rev else (x+shift,y+shift,z+shift))
 return np.array(v),np.array(f)
