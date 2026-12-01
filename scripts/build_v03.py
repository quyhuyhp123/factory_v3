from pathlib import Path
src=(Path(__file__).resolve().parents[1] / 'scripts/build_company_map.py').read_text(encoding='utf8')
import bpy
from mathutils import Vector
exec(src[:src.index('# A provisional')])
# Trace drawing coordinates at an estimated 0.04 metres per pixel.
def X(u):return (u-558)*.04
def Y(v):return (858-v)*.04
def W(a,b,c,d):wall('Partition',(X(a),Y(b)),(X(c),Y(d)))
def floor(n,a,b,c,d,m):
 box(n,((X(a)+X(c))/2,(Y(b)+Y(d))/2,-.06),((c-a)*.04,(d-b)*.04,.12),m)
floor('Circulation',558,97,1073,858,carpet)
for a,b,c,d in [(558,97,1073,97),(558,858,1073,858),(558,97,558,858),(1073,97,1073,858),(558,239,803,239),(558,380,803,380),(558,701,803,701),(943,224,1073,224),(943,326,951,326),(978,326,1073,326),(943,485,1073,485),(943,615,951,615),(978,615,1073,615),(1009,677,1073,677),(1009,677,1009,858)]:W(a,b,c,d)
for x,a,b in [(943,224,326),(943,485,615),(803,239,290),(803,318,380),(803,701,755),(803,785,858)]:W(x,a,x,b)
for v in [326,615]:
 box('WC_door_open_inward',(X(952),Y(v)+.52,1.05),(.045,1.02,2.1),white)
for a,b in [(380,429),(460,573),(604,701)]:glasswall(X(803),Y(b),Y(a))
for n,a,b,c,d,m in [('Work',558,380,803,701,dark),('Cafe',943,326,1073,485,wood),('Debug',558,701,803,858,dark)]:
 o=box(n+'_finish',((X(a)+X(c))/2,(Y(b)+Y(d))/2,.005),((c-a)*.04,(d-b)*.04,.01),m)
exec(src[src.index('for x in [-7.7'):src.index('def chair')].replace('[-7.7,-4.7]','[2.2,6.7]').replace('[-6,-2,2,6,9]','[2.7,8.2,11.7,15.1,17.5]'))
exec(src[src.index('def chair'):src.index('for x,y in [(4.2')])
for x,y in [(16.9,16.7),(19,19.4)]:
 cyl('Cafe_table',(x,y,.74),.50,.06,white);cyl('Pedestal',(x,y,.37),.09,.74,black)
 for k in [-1,1]:chair(x+k*.86,y,k*math.pi/2)
box('Coffee bar',(18.65,20.8,.52),(3.0,.68,1.04),teal);box('Counter top',(18.65,20.8,1.07),(3.1,.72,.06),white)
for z in [.1,1.4,2.7]:box('Window rail',(20.49,18.1,z),(.07,6.15,.06),black)
box('Window',(20.48,18.1,1.5),(.035,6.15,2.6),glass)
for y in [15.1,17,19,21.1]:box('Mullion',(20.43,y,1.45),(.06,.05,2.8),black)
for y in [7.83,8.64]:box('Lift door',(X(1034),y,1.1),(.12,.80,2.2),steel)
W(1034,615,1034,632);W(1034,673,1034,677)
for label,u,v in [('DEBUG',600,830),('LAM VIEC',595,671),('CAFE',960,472),('WC',981,286),('WC',981,573),('THANG MAY',960,660)]:
 text(label,(X(u),Y(v),.023),.36,teal)
o=bpy.data.objects.new('G1_SPAWN',None);collections['06_Simulation_Markers'].objects.link(o);o.location=(15,8,0)
exec(src[src.index('def camera'):src.index("cam=camera")])
cam=camera('Mat bang',(10.3,15.2,50),(10.3,15.2,0),35);s.camera=cam
s.render.engine='CYCLES';s.cycles.samples=4;s.cycles.use_denoising=True
s.world=bpy.data.worlds.new('Daylight');s.world.color=(.65,.65,.65)
bpy.ops.object.light_add(type='AREA',location=(10,15,25));bpy.context.object.data.energy=5200;bpy.context.object.data.size=15
s.render.resolution_x=850;s.render.resolution_y=1050;s.render.resolution_percentage=100
for a in bpy.context.screen.areas:
 if a.type=='VIEW_3D':a.spaces.active.region_3d.view_perspective='CAMERA'
s['Scale_note']='Estimated scale 0.04 m per sketch pixel'
s.render.filepath=OUT+'/floorplan_v03.png'
bpy.ops.wm.save_as_mainfile(filepath=OUT+'/company_map_v03.blend')
bpy.ops.render.render(write_still=True)

