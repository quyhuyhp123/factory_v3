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
floor('Circulation',275,239,558,858,carpet)
floor('Circulation',558,97,1073,858,carpet)
for a,b,c,d in [(558,97,1073,97),(275,858,1073,858),(558,97,558,194),(558,222,558,239),(275,239,275,858),(1073,97,1073,858),(275,701,466,701),(494,701,803,701),(943,224,1073,224),(943,326,1073,326),(943,485,1073,485),(943,615,951,615),(978,615,1073,615),(1009,677,1073,677),(1009,677,1009,858)]:W(a,b,c,d)
for x,a,b in [(943,224,248),(943,276,326),(943,485,615),(803,701,755),(803,785,858)]:W(x,a,x,b)
box('Upper WC door',(X(943)+.53,Y(276)-.00,1.05),(1.02,.045,2.1),white)
for v in [615]:
 box('WC_door_open_inward',(X(952),Y(v)+.52,1.05),(.045,1.02,2.1),white)
for a,b in [(239,300),(328,429),(460,573),(604,701)]:glasswall(X(803),Y(b),Y(a))
for n,a,b,c,d,m in [('Work',275,239,803,701,dark),('Cafe',943,326,1073,485,wood),('Debug',275,701,803,858,dark)]:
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
# North meeting suite with a shared access aisle.
floor('Meeting_5_floor',275,97,558,239,dark)
for a,b,c,d in [(275,97,558,97),(275,97,275,239)]:
 W(a,b,c,d)
for i in range(4):
 left=558+i*129
 right=min(left+129,1073)
 if i:W(left,97,left,182)
 W(left,182,left+12,182);W(left+40,182,right,182)
def suite(number,x,y,sign,orientation):
 group='Meeting_'+str(number)
 c=bpy.data.collections.new(group);s.collection.children.link(c);collections[group]=c
 for dx in [-.60,.60]:
  for dy in [-.36,.36]:
   box('Table_'+str(number),(x+dx,y+dy,.75),(1.198,.718,.065),wood,group)
   for lx in [-.48,.48]:
    box('Support',(x+dx+lx,y+dy,.36),(.055,.53,.72),black,group)
 for dx in [-.84,0,.84]:
  for side in [-1,1]:
   yy=y+side*1.02
   box('Seat',(x+dx,yy,.45),(.48,.45,.09),cream,group)
   box('Back',(x+dx,yy+side*.20,.69),(.48,.065,.47),teal,group)
   cyl('Chair base',(x+dx,yy,.23),.075,.42,black,group)
 sx,sy=sign
 plaque=box('Door plaque '+str(number),(sx,sy,1.62),(.67,.035,.34),teal,group)
 plaque.rotation_euler.z=orientation
 normal=(math.sin(orientation),-math.cos(orientation))
 text('P. '+str(number),(sx+normal[0]*.024-.24*math.cos(orientation),sy+normal[1]*.024-.24*math.sin(orientation),1.53),.21,white,(math.pi/2,0,orientation),group)
 text('P. '+str(number),(x-.51,y-.13,.786),.40,white,c=group)
for i in range(4):
 left=558+i*129
 suite(4-i,X(left+68),Y(139),(X(left+52),Y(182)-.09),0)

# Extend P5 south and enclose the adjoining room with an aisle-facing entrance.
W(558,239,558,392)
W(275,392,803,392)
W(558,239,803,239)

# Separate the west half of Debug; leave a connecting doorway.
W(531,701,531,858)

suite(5,X(417),Y(240),(X(558)+.09,Y(232)),math.pi/2)
# Add workstations using the same geometry as the existing rows.
desk_code=src[src.index('for x in [-7.7'):src.index('def chair')]
rows='[8.2,11.7,15.1,17.5]'
exec(desk_code.replace('[-7.7,-4.7]','[-4.85,-1.30]').replace('[-6,-2,2,6,9]',rows))
for center_y in [7.85,10.85,13.85,16.85]:
 before=set(bpy.data.objects)
 exec(desk_code.replace('[-7.7,-4.7]','[-9.45]').replace('[-6,-2,2,6,9]','[center_y]').replace("'Office_desk'","'Executive_desk'").replace('(2.0,1.0,.07),white','(2.48,1.10,.07),wood'))
 for part in set(bpy.data.objects)-before:
  dx=part.location.x+9.45
  dy=part.location.y-center_y
  part.location.x=-9.45+dy
  part.location.y=center_y-dx
  part.rotation_euler.z-=math.pi/2
group='Meeting_5'
for obj in list(collections[group].objects):
 if obj.type!='FONT' and not obj.name.startswith('Door plaque'):
  bpy.data.objects.remove(obj,do_unlink=True)
 elif obj.type=='FONT' and abs(obj.rotation_euler.x)<.1:
  obj.location=(X(417)-.5,Y(240)-2.65,.79)
cx,cy=X(417),Y(240)
layout=[(cx+(i-1.5)*1.2,cy-2.5,0) for i in range(4)]
for sign in [-1,1]:
 for i in range(3):
  layout.append((cx+sign*2.04,cy-1.54+i*1.2,sign*math.pi/2))
for tx,ty,angle in layout:
 top=box('P5_Table',(tx,ty,.75),(1.198,.718,.065),wood,group);top.rotation_euler.z=angle
 for side in [-1,1]:
  leg=box('P5_Support',(tx+side*.48*math.cos(angle),ty+side*.48*math.sin(angle),.36),(.055,.53,.72),black,group);leg.rotation_euler.z=angle
 sx,sy=tx+.75*math.sin(angle),ty-.75*math.cos(angle)
 seat=box('P5_Seat',(sx,sy,.45),(.48,.45,.09),cream,group);seat.rotation_euler.z=angle
 back=box('P5_Back',(sx+.2*math.sin(angle),sy-.2*math.cos(angle),.69),(.48,.065,.47),teal,group);back.rotation_euler.z=angle
 cyl('P5_Chair_base',(sx,sy,.23),.08,.42,black,group)
box('Lectern base',(cx,cy+2.6,.05),(.88,.65,.1),black,group)
box('Lectern body',(cx,cy+2.6,.55),(.68,.43,1.0),wood,group)
lectern=box('Lectern top',(cx,cy+2.6,1.09),(.94,.63,.07),wood,group);lectern.rotation_euler.x=-.13
for part in collections[group].objects:
 if part.name.startswith(('P5_', 'Lectern')) or (part.type=='FONT' and abs(part.rotation_euler.x)<.1):
  part.location.x=2*cx-part.location.x
  part.location.y=2*cy-part.location.y
  if part.type!='FONT':part.rotation_euler.z+=math.pi
  else:part.location.x=cx-.51
o=bpy.data.objects.new('G1_SPAWN',None);collections['06_Simulation_Markers'].objects.link(o);o.location=(15,8,0)
exec(src[src.index('def camera'):src.index("cam=camera")])
cam=camera('Mat bang',(4.6,15.2,50),(4.6,15.2,0),42);s.camera=cam
s.render.engine='CYCLES';s.cycles.samples=4;s.cycles.use_denoising=True
s.world=bpy.data.worlds.new('Daylight');s.world.color=(.65,.65,.65)
bpy.ops.object.light_add(type='AREA',location=(10,15,25));bpy.context.object.data.energy=5200;bpy.context.object.data.size=15
s.render.resolution_x=850;s.render.resolution_y=1050;s.render.resolution_percentage=100
for a in bpy.context.screen.areas:
 if a.type=='VIEW_3D':a.spaces.active.region_3d.view_perspective='CAMERA'
s['Scale_note']='Estimated scale 0.04 m per sketch pixel'
s.render.filepath=OUT+'/floorplan_v10.png'
bpy.ops.wm.save_as_mainfile(filepath=OUT+'/company_map_v10.blend')
bpy.ops.render.render(write_still=True)









