import numpy as np, struct, json, csv, os
def load(fn):
    d=open(fn,'rb').read(); n=struct.unpack('<I',d[80:84])[0]
    return np.frombuffer(d[84:],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]),count=n)['v'].reshape(-1,3,3).astype(float)
CAN=np.array([[2,1,1],[1,2,1],[1,1,2]])/120.0
def geom(T):  # T in metres; returns volume, centroid, second moment C=∫xx^T dV about origin
    V=0;S=np.zeros(3);C=np.zeros((3,3))
    for a,b,c in T:
        A=np.column_stack([a,b,c]); d=np.linalg.det(A)
        V+=d/6; S+=d/24*(a+b+c); C+=d*A@CAN@A.T
    return V,S/V,C
def props(T,rho=None,mass=None):
    V,c,C=geom(T)
    assert V>0, "inverted mesh"
    if mass is None: mass=rho*V
    k=mass/V; Cc=k*C-mass*np.outer(c,c)   # second moment about COM
    I=np.trace(Cc)*np.eye(3)-Cc
    return dict(volume_m3=V,mass=mass,com=c,I=I)
mm=1e-3
# materials (typical values at about 12 % moisture; adjust to your stock)
MAT={'beech':('Beech hardwood',720),'birch':('Birch plywood',680),'petg':('PETG, 100 % infill',1270),'steel':('Steel S235',7850)}
PART={ # part file -> (name, material key, qty, in-position instances)
 '02_rail_strip':('Rail strip','beech',['rail_strip_1','rail_strip_2']),
 '03_rail':('Rail (dovetail)','beech',['rail_1','rail_2']),
 '04_runner':('Runner','beech',['runner_1','runner_2','runner_3','runner_4']),
 '05_carriage_plate':('Carriage plate','birch',['carriage_plate']),
 '06_steel_plate':('Steel plate (optional, replaced by the Unitree fixed plate)','steel',['steel_plate']),
 '08_rack_spacer':('Rack spacer','beech',['rack_spacer']),
 '11_trough_floor':('Cable trough floor','birch',['trough_floor']),
 '12_trough_side':('Cable trough side','birch',['trough_side_1','trough_side_2']),
 '13_chain_block':('Drag chain block','beech',['chain_block_1','chain_block_2']),
 '14_hard_stop':('Hard stop','beech',['hard_stop_1','hard_stop_2','hard_stop_3','hard_stop_4']),
 '15_brake_block':('Brake block','beech',[]),
 '16_gear_B_spur_m3_16t':('Gear B, m3 16T, with hub','petg',['gear_B_spur_m3_16t']),
 '17_rack_B_involute_m3':('Rack B, m3','birch',['rack_B_involute_m3']),
}
rows=[];inst={}
for f,(name,mk,places) in PART.items():
    T=load(f'nb/stl_parts/{f}.stl')*mm; p=props(T,rho=MAT[mk][1])
    rows.append(dict(file=f+'.stl',part=name,material=MAT[mk][0],density=MAT[mk][1],qty=max(1,len(places)),frame='part (STL file origin)',**p))
    for pl in places:
        Ta=load(f'nb/in_position/{pl}.stl')*mm; inst[pl]=dict(part=name,material=MAT[mk][0],**props(Ta,rho=MAT[mk][1]))
# bought parts modelled as uniform boxes / meshes with catalogue or estimated mass
def boxT(x0,x1,y0,y1,z0,z1):
    v=np.array([[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]])*mm
    F=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
    return np.array([[v[a],v[b],v[c]] for a,b,c in F])
MOTOR_MASS=1.9  # estimate, see notes
inst['motor_nema23']=dict(part='NEMA 23 closed-loop motor (StepperOnline 23HS45-4204D-E1000), body 57 x 57 x 138 mm',material='Steel/aluminium/copper (lumped)',**props(boxT(-28.5,28.5,-178.5,-121.5,62,200),mass=MOTOR_MASS))
dc=load('nb/in_position/drag_chain.stl')*mm
inst['drag_chain']=dict(part='Drag chain, 15 x 30 mm nylon, about 0.65 m (whole chain, at mid-travel)',material='Nylon PA6 (lumped)',**props(dc,mass=0.10))
for s in ('minus','plus'):
    inst['limit_switch_'+s]=dict(part='Limit switch (roller lever microswitch)',material='Plastic/metal (lumped)',**props(load(f'nb/in_position/limit_switch_{s}.stl')*mm,mass=0.010))
    inst['switch_dog_'+s]=dict(part='Switch trigger block',material=MAT['beech'][0],**props(load(f'nb/in_position/switch_dog_{s}.stl')*mm,rho=720))
# combine helper (parallel axis)
def combine(names,extra=None):
    items=[inst[n] for n in names]+(extra or [])
    m=sum(i['mass'] for i in items); c=sum(i['mass']*i['com'] for i in items)/m; I=np.zeros((3,3))
    for i in items:
        d=i['com']-c; I+=i['I']+i['mass']*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
    return dict(mass=m,com=c,I=I)
half_chain=dict(mass=inst['drag_chain']['mass']/2,com=np.array([0,0.175,0.053]),I=np.zeros((3,3)))  # moving half, lumped at carriage end
moving=['runner_1','runner_2','runner_3','runner_4','carriage_plate','gear_B_spur_m3_16t','motor_nema23','switch_dog_minus','switch_dog_plus','chain_block_2']
CAR=combine(moving,[half_chain])
fixed=[k for k in inst if k not in moving+['steel_plate','drag_chain']]
FIX=combine(fixed)
def fm(x): return float(f"{x:.6g}")
def rowout(name,mat,p,frame,qty=1,fn=''):
    I=p['I'];c=p['com']
    return [fn,name,mat,qty,fm(p['mass']),fm(c[0]),fm(c[1]),fm(c[2]),fm(I[0,0]),fm(I[1,1]),fm(I[2,2]),fm(I[0,1]),fm(I[0,2]),fm(I[1,2]),frame]
hdr=['file','part','material','qty','mass_kg','com_x_m','com_y_m','com_z_m','Ixx','Iyy','Izz','Ixy','Ixz','Iyz','frame']
os.makedirs('mp',exist_ok=True)
with open('mp/parts_own_frame.csv','w',newline='') as f:
    w=csv.writer(f);w.writerow(hdr)
    for r in rows: w.writerow(rowout(r['part'],f"{r['material']} ({r['density']} kg/m3)",r,'part frame: STL file origin',r['qty'],r['file']))
with open('mp/instances_assembly_frame.csv','w',newline='') as f:
    w=csv.writer(f);w.writerow(hdr)
    for k,p in inst.items(): w.writerow(rowout(p['part'],p['material'],p,'assembly frame',1,k))
    w.writerow(rowout('MOVING CARRIAGE (sum, carriage at x=0)','combined',CAR,'assembly frame'))
    w.writerow(rowout('FIXED BASE PARTS (sum)','combined',FIX,'assembly frame'))
# URDF inertial for the carriage link, origin at assembly-frame point (0,0,0) when q=0
I=CAR['I'];c=CAR['com']
urdf=f'''<!-- Moving carriage of the Z1 7th axis. Link frame = assembly frame at q = 0.
     Joint: prismatic along +X, limits -0.5 .. 0.5 m. Add the Z1 base on top (top of carriage plate z = 0.062 m;
     the Unitree fixed plate is NOT included here). -->
<link name="axis_carriage">
  <inertial>
    <origin xyz="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" rpy="0 0 0"/>
    <mass value="{CAR['mass']:.4f}"/>
    <inertia ixx="{I[0,0]:.6e}" iyy="{I[1,1]:.6e}" izz="{I[2,2]:.6e}" ixy="{I[0,1]:.6e}" ixz="{I[0,2]:.6e}" iyz="{I[1,2]:.6e}"/>
  </inertial>
</link>
<joint name="axis_joint" type="prismatic">
  <parent link="world"/><child link="axis_carriage"/>
  <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
  <limit lower="-0.5" upper="0.5" effort="300" velocity="0.5"/>
  <dynamics damping="20" friction="25"/>
</joint>
'''
open('mp/carriage_link.urdf.xml','w').write(urdf)
json.dump(dict(parts=[dict(file=r['file'],part=r['part'],material=r['material'],density_kg_m3=r['density'],qty=r['qty'],frame='part',mass_kg=r['mass'],com_m=list(r['com']),inertia_com_kg_m2=r['I'].tolist()) for r in rows],
  instances={k:dict(part=p['part'],material=p['material'],frame='assembly',mass_kg=p['mass'],com_m=list(p['com']),inertia_com_kg_m2=p['I'].tolist()) for k,p in inst.items()},
  moving_carriage=dict(mass_kg=CAR['mass'],com_m=list(CAR['com']),inertia_com_kg_m2=CAR['I'].tolist(),members=moving+['half drag chain']),
  fixed_base=dict(mass_kg=FIX['mass'],com_m=list(FIX['com']),inertia_com_kg_m2=FIX['I'].tolist())),open('mp/mass_properties.json','w'),indent=1)
for r in rows: print(f"{r['part'][:34]:34s} {r['mass']:.4f} kg  com {np.round(r['com']*1000,1)} mm")
print("CARRIAGE",round(CAR['mass'],3),np.round(CAR['com']*1000,1),np.round(np.diag(CAR['I']),5))
print("FIXED",round(FIX['mass'],3))
# sanity check: rail strip analytic box inertia vs mesh (holes small)
r=rows[0];m=r['mass'];a,b,cc=1.4,0.07,0.012
print("strip Ixx mesh",r['I'][0,0],"box",m/12*(b*b+cc*cc),"Izz",r['I'][2,2],m/12*(a*a+b*b))
