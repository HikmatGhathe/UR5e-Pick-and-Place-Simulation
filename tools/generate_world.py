"""Regenerate the self-contained Webots world from the DH/config values."""
from pathlib import Path
import sys, json, math
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers/cell_controller'))
from kinematics import DH, TOOL, rotation_error
c=json.loads((ROOT/'controllers/cell_controller/config.json').read_text())
def vec(x): return ' '.join(f'{v:.8g}' for v in x)
def rot(rx): return f'1 0 0 {rx:.10g}'
def appearance(color):return f'PBRAppearance {{ baseColor {vec(color)} roughness 0.48 metalness 0.08 }}'
def shape(size,color):return f'Shape {{ appearance {appearance(color)} geometry Box {{ size {vec(size)} }} }}'
def box(pos,size,color,rotation='0 0 1 0'):return f'Pose {{ translation {vec(pos)} rotation {rotation} children [ {shape(size,color)} ] }}'
def sphere(radius,color):return f'Shape {{ appearance {appearance(color)} geometry Sphere {{ radius {radius} subdivision 2 }} }}'
def axis_angle(R):
    v=rotation_error(R,np.eye(3)); a=np.linalg.norm(v)
    return vec([*(v/a if a>1e-8 else [0,0,1]),a])
def align_z(v):
    z=np.array(v)/np.linalg.norm(v); ref=np.array([0.,1.,0.]) if abs(z[1])<.95 else np.array([1.,0.,0.]); x=np.cross(ref,z);x/=np.linalg.norm(x);y=np.cross(z,x)
    return axis_angle(np.column_stack([x,y,z]))
blue=(.24,.58,.76); light=(.77,.81,.84); dark=(.13,.18,.23)
def fingers():
    out=box([0,0,.035],[.17,.085,.07],dark)+'\nDEF TCP Pose { translation 0 0 '+str(TOOL)+' children [ Shape { appearance PBRAppearance { baseColor 0.1 0.9 0.3 emissiveColor 0.03 0.3 0.06 } geometry Sphere { radius 0.007 } } ] }\n'
    for i,sign in enumerate([-1,1]):
        out+=f'''SliderJoint {{
 jointParameters JointParameters {{ axis {-sign} 0 0 minStop 0 maxStop 0.025 }}
 device [ LinearMotor {{ name "finger_{i}" minPosition 0 maxPosition 0.025 maxVelocity 0.10 maxForce 50 }} PositionSensor {{ name "finger_sensor_{i}" }} ]
 endPoint Solid {{ translation {sign*.074} 0 .11 name "finger_{i}" children [ {shape([.016,.046,.09],light)} ] }}
}}\n'''
    return out

def joint(i):
    a,d,al=DH[i]; R=np.array([[1,0,0],[0,math.cos(al),-math.sin(al)],[0,math.sin(al),math.cos(al)]])
    v=-R.T@np.array([a,0,d]); length=np.linalg.norm(v); radius=[.065,.044,.04,.043,.037,.035][i]
    geometry=box(v/2,[radius*1.6,radius*1.6,max(.045,length)],light,align_z(v) if length else '0 0 1 0')+'\n'+sphere(radius,blue)
    if i==0:geometry+='\n'+box([0,0,0],[.13,.11,.08],blue)
    return f'''HingeJoint {{
 jointParameters HingeJointParameters {{ axis 0 0 1 anchor 0 0 0 minStop -6.2831853 maxStop 6.2831853 }}
 device [ RotationalMotor {{ name "joint_{i+1}" minPosition -6.2831853 maxPosition 6.2831853 maxVelocity 1.5 maxTorque 150 }} PositionSensor {{ name "encoder_{i+1}" }} ]
 endPoint Solid {{ translation {vec([a,0,d])} rotation {rot(al)} name "link_{i+1}" children [
 {geometry}
 {joint(i+1) if i<5 else fingers()}
 ] }}
}}'''
# Camera orientation: Webots camera looks down its local -Z; local +Y is screen up.
eye=np.array([2.35,-3.0,2.65]); target=np.array([.25,.04,.83]); z=eye-target;z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x); y=np.cross(z,x)
world=f'''#VRML_SIM R2025a utf8
WorldInfo {{ basicTimeStep 32 coordinateSystem "ENU" }}
Viewpoint {{ orientation {axis_angle(np.column_stack([x,y,z]))} position {vec(eye)} fieldOfView 0.72 }}
Background {{ skyColor [ 0.12 0.16 0.22 ] }}
DirectionalLight {{ direction -0.5 0.3 -1 intensity 1.4 ambientIntensity 0.55 }}
DirectionalLight {{ direction 0.4 -0.8 -0.6 intensity 0.65 ambientIntensity 0.2 }}
{box([0,0,-.045],[4,3.8,.09],(.23,.29,.34))}
{box([0,0,.365],[.26,.26,.73],dark)}
{box([0,0,.735],[.34,.34,.03],light)}
DEF ARM Robot {{ translation 0 0 {c['base_height']} name "UR5e-dimensional model" controller "cell_controller" supervisor TRUE synchronization TRUE children [
{box([0,0,.025],[.17,.17,.05],dark)}
{joint(0)}
] }}
'''
# Conveyor has a clear belt and visible rollers; transport is performed by software.
world+=box([.83,-.28,.69],[.90,.20,.12],dark)+'\n'
for x in np.linspace(.42,1.24,21):world+=box([x,-.28,.745],[.024,.185,.01],(.36,.43,.48))+'\n'
for x in [.48,1.17]:
    for y in [-.35,-.21]:world+=box([x,y,.33],[.045,.045,.66],dark)+'\n'
for y in [-.389,-.171]:world+=box([.83,y,.775],[.9,.018,.05],blue)+'\n'
# photoeye visual and pick line
world+=box([.5,-.415,.81],[.045,.04,.12],dark)+'\n'+box([.5,-.145,.81],[.045,.04,.12],dark)+'\n'
world+=box([.5,-.28,.752],[.012,.18,.004],(.1,.95,.25))+'\n'
for r,(x,y) in c['stations'].items():
    color={'A':(.86,.24,.14),'B':(.12,.48,.92),'PALLET':(.95,.74,.15)}[r]
    world+=box([x,y,.72],[.27,.27,.06],color)+'\n'
    for dx in [-.10,.10]:
        for dy in [-.10,.10]:world+=box([x+dx,y+dy,.345],[.035,.035,.69],dark)+'\n'
    if r=='PALLET':
        for off in [-.10,0,.10]:world+=box([x+off,y,.745],[.055,.25,.01],(.45,.31,.16))+'\n'
    else:
        for dx in [-.135,.135]:world+=box([x+dx,y,.77],[.01,.27,.035],color)+'\n'
# Floor boundary stripe and safety posts (decorative, not a physical guard).
for x in [-1.25,1.45]:world+=box([x,.05,.003],[.022,1.9,.006],(.95,.75,.12))+'\n'
for y in [-.9,1.0]:world+=box([.10,y,.003],[2.7,.022,.006],(.95,.75,.12))+'\n'
# Pool: 6 on conveyor + 1 in gripper + 12 sorted, with spare entries.
for i in range(24):
    world+=f'DEF PACKAGE_{i} Pose {{ translation 0 0 -10 children [ Shape {{ appearance DEF COLOR_{i} PBRAppearance {{ baseColor .8 .6 .2 roughness .75 }} geometry Box {{ size {vec(c["box_size"])} }} }} ] }}\n'
(ROOT/'worlds/sorting_cell.wbt').write_text(world,encoding='utf-8')
print('Generated worlds/sorting_cell.wbt')
