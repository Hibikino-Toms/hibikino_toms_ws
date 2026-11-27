from pathlib import Path
import numpy as np, json, math, cadquery as cq
from scipy.interpolate import CubicSpline
OUT=Path(__file__).resolve().parents[1]/'output';OUT.mkdir(exist_ok=True)
SCALE=.15

def xy(u,v,z): return [(u-1065)*SCALE,(465-v)*SCALE,z+.4]
def unit(v):
 v=np.array(v,dtype=float);return v/np.linalg.norm(v)
def frame(n):
 n=unit(n);ref=np.array([1.,0,0]);u=unit(ref-n*np.dot(ref,n));v=np.cross(n,u);return u,v,n
fruits=[
 dict(id='T1',name='赤・房の根元側',pixel=[1154,706],center=xy(1154,706,22.5),size=[52,47,45],normal=[.09,.10,.991],color=[.66,.045,.028],leaf=[36,32,30,34,38]),
 dict(id='T2',name='赤橙・奥側',pixel=[808,352],center=xy(821,352,42),size=[47,50,46],normal=[-.025,.14,.990],color=[.82,.15,.035],leaf=[28,31,27,30,29]),
 dict(id='T3',name='赤・中央下側',pixel=[839,639],center=xy(839,639,21.5),size=[44,41,43],normal=[.04,-.035,.998],color=[.68,.045,.028],leaf=[24,27,25,26,24]),
 dict(id='T4',name='橙・上に重なる果実',pixel=[692,756],center=xy(692,756,60),size=[52,48,50],normal=[-.25,.78,.574],color=[.91,.265,.045],leaf=[27,29,24,26,28]),
 dict(id='T5',name='緑・奥側',pixel=[554,369],center=xy(554,369,21),size=[44,42,42],normal=[.26,-.025,.965],color=[.35,.55,.055],leaf=[21,23,22,21,24]),
 dict(id='T6',name='緑・手前側',pixel=[514,643],center=xy(514,650,21),size=[43,42,42],normal=[.42,.35,.837],color=[.39,.58,.065],leaf=[24,25,23,24,22])]
parts=[];meshes=[]
def add(shape,name,color):
 assert shape.isValid(),name
 assert len(shape.Solids())>0,name
 parts.append((name,shape,color))
 verts,tris=shape.tessellate(.22,.16)
 meshes.append(dict(name=name,color=color,vertices=[v.toTuple() for v in verts],faces=[list(t) for t in tris]))
 return shape

def place(shape,c,n):
 u,v,n=frame(n)
 m=cq.Matrix([[u[0],v[0],n[0],c[0]],[u[1],v[1],n[1],c[1]],[u[2],v[2],n[2],c[2]],[0,0,0,1]])
 return shape.moved(cq.Plane(cq.Vector(*c),xDir=cq.Vector(*u),normal=cq.Vector(*n)).location)

def fruit_shape(f):
 dx,dy,h=f['size'];rx=dx/2;rz=h/2
 th=np.linspace(0,np.pi,31)
 rr=rx*np.sin(th)*(1+.020*np.cos(2*th)+.008*np.cos(th))
 zz=rz*np.cos(th)-1.8*np.exp(-(th/.27)**2)+.45*np.exp(-((np.pi-th)/.19)**2)
 rr[0]=rr[-1]=0
 pts=list(zip(rr,zz))
 w=cq.Workplane('XZ').moveTo(*pts[0]).spline(pts[1:],includeCurrent=True).lineTo(*pts[0]).close().revolve(360,(0,0),(0,1)).val()
 if dy!=dx: w=w.transformGeometry(cq.Matrix([[1,0,0,0],[0,dy/dx,0,0],[0,0,1,0],[0,0,0,1]]))
 return place(w,f['center'],f['normal'])

def loft_tube(points,diams):
 p=np.array(points,float);ss=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))];sp=CubicSpline(ss,p,axis=0,bc_type='natural')
 t=np.linspace(0,ss[-1],max(8,int(ss[-1]/5)+1));wires=[]
 for a in t:
  pos=sp(a);n=unit(sp(a,1));r=np.interp(a,ss,np.array(diams)/2)
  wires.append(cq.Wire.makeCircle(float(r),cq.Vector(*pos),cq.Vector(*n)))
 return cq.Solid.makeLoft(wires),float(np.sum(np.linalg.norm(np.diff(sp(np.linspace(0,ss[-1],400)),axis=0),axis=1)))

for f in fruits:
 add(fruit_shape(f),f['id']+'_fruit',f['color'])
 n=unit(f['normal']);f['normal']=n.tolist();f['calyx_center']=(np.array(f['center'])+n*(f['size'][2]/2+.2)).tolist()

main_pts=[xy(1065,450,57),xy(1075,493,57),xy(925,503,60),xy(813,476,61),xy(665,476,57),xy(625,432,48),xy(595,378,40)]
main_d=[4.8,4.7,4.3,4.0,3.6,3.1,2.7]
shape,length=loft_tube(main_pts,main_d);add(shape,'S0_truss_axis',[.115,.235,.070])
stems=[dict(id='S0',parent='cut end',target='T5-side tip',points=main_pts,diameters=main_d,length=length)]
# Six individual pedicels. Internal hidden portions are geometric estimates.
branchspec=[
 ('T1',main_pts[1],[xy(1110,550,56),xy(1140,611,51)],[3.2,3.2,2.9,2.6]),
 ('T2',main_pts[3],[xy(812,424,63),xy(805,370,64)],[3.2,3.0,2.8,2.6]),
 ('T3',main_pts[2],[xy(894,555,54),xy(861,611,46)],[2.9,2.7,2.6,2.4]),
 ('T4',main_pts[4],[xy(672,531,66),xy(652,586,73)],[3.1,2.9,2.7,2.5]),
 ('T5',main_pts[-2],[xy(608,412,45)],[2.8,2.6,2.4]),
 ('T6',main_pts[4],[xy(624,531,49),xy(584,582,41)],[3.0,2.8,2.6,2.3])]
for k,start,mids,dd in branchspec:
 f=next(f for f in fruits if f['id']==k);points=[start]+mids+[f['calyx_center']]
 shape,length=loft_tube(points,dd);add(shape,'S_'+k+'_pedicel',[.13,.26,.075])
 stems.append(dict(id='S_'+k,parent='S0',target=k,points=points,diameters=dd,length=length))
 # Minor junction swelling closes the shared branch origin.
 add(cq.Solid.makeSphere(dd[0]*.57,cq.Vector(*start),angleDegrees1=-90,angleDegrees2=90),'J_'+k,[.12,.245,.07])

for i,f in enumerate(fruits):
 u,v,n=frame(f['normal']);c=np.array(f['calyx_center']);leaves=[]
 hub=place(cq.Workplane('XY').sphere(3.1).val().transformGeometry(cq.Matrix([[1,0,0,0],[0,1,0,0],[0,0,.45,0],[0,0,0,1]])),c,n)
 leaves.append(hub)
 for j,L in enumerate(f['leaf']):
  a=j*2*np.pi/5+.25+i*.27;rad=u*np.cos(a)+v*np.sin(a);tang=-u*np.sin(a)+v*np.cos(a)
  wires=[]
  for frac,width,thick,drop in [(0,1.4,.70,0),(.26,3.3,.65,0.0),(.65,1.8,.40,-.5),(1,.055,.045,1.4)]:
   pos=c+rad*(2+L*frac)+n*drop
   plane=cq.Plane(cq.Vector(*pos),xDir=cq.Vector(*tang),normal=cq.Vector(*rad))
   wire=cq.Workplane(plane).ellipse(width,thick).val();wires.append(wire)
  leaves.append(cq.Solid.makeLoft(wires))
 add(cq.Compound.makeCompound(leaves),f['id']+'_calyx',[.12,.255,.065])

ass=cq.Assembly(name='Tomato_truss_R1',metadata={'units':'mm','source':'8 user photographs; approximate reconstruction'})
for name,shape,col in parts: ass.add(shape,name=name,color=cq.Color(*col))
ass.save(str(OUT/'tomato_truss_R1.step'))
compound=cq.Compound.makeCompound([s for _,s,_ in parts])
cq.exporters.export(compound,str(OUT/'tomato_truss_R1.stl'),tolerance=.22,angularTolerance=.16)
bb=compound.BoundingBox();bounds={'min':[bb.xmin,bb.ymin,bb.zmin],'max':[bb.xmax,bb.ymax,bb.zmax],'size':[bb.xlen,bb.ylen,bb.zlen]}
# All fruit surface bounds, and the individual fruit dimensions actually generated.
fb=cq.Compound.makeCompound([s for name,s,col in parts if name.endswith('_fruit')]).BoundingBox()
fruit_bounds={'min':[fb.xmin,fb.ymin,fb.zmin],'max':[fb.xmax,fb.ymax,fb.zmax],'size':[fb.xlen,fb.ylen,fb.zlen]}
params=dict(version='R1',unit='mm',photo='IMG_8258.jpeg',reference_pixel=[1065,465],top_effective_mm_per_pixel=SCALE,fruits=fruits,stems=stems,bounds=bounds,fruit_bounds=fruit_bounds,part_count=len(parts),limitations='Manual geometric reconstruction, not a calibrated scan. Ruler/fruit perspective differs. Hidden stem portions and depth inferred.')
(OUT/'tomato_truss_R1_parameters.json').write_text(json.dumps(params,ensure_ascii=False,indent=2))
(OUT/'tomato_truss_R1_mesh.json').write_text(json.dumps(meshes))
print(json.dumps({'bounds':bounds,'fruit_bounds':fruit_bounds,'parts':len(parts),'solids':len(compound.Solids()),'all_valid':all(s.isValid() for _,s,_ in parts)}))
# Parametric ellipsoid clearance diagnostic (negative = possible overlap; bodies are mildly dimpled).
for i in range(6):
 for j in range(i):
  a,b=fruits[i],fruits[j];vec=np.array(b['center'])-a['center'];d=np.linalg.norm(vec);q=vec/d
  def support(f):
   u,v,n=frame(f['normal']);R=np.column_stack([u,v,n]);r=np.array(f['size'])/2;return np.sqrt(np.sum((r*(R.T@q))**2))
  gap=d-support(a)-support(b)
  if gap<1: print('fruit_clearance',a['id'],b['id'],round(gap,2))
