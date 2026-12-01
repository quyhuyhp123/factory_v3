from pathlib import Path
import bpy, math, os, json
from mathutils import Vector
OUT=str(Path(__file__).resolve().parents[1] / 'output')
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene
s.unit_settings.system='METRIC'
s.unit_settings.scale_length=1
collections={}
for name in ['01_Architecture','02_Glass_Office','03_Pantry_Lounge','04_Details','05_Ceiling_Toggle','06_Simulation_Markers','07_Presentation']:
 c=bpy.data.collections.new(name);s.collection.children.link(c);collections[name]=c
def move(o,c):
 for old in list(o.users_collection):old.objects.unlink(o)
 collections[c].objects.link(o)
def mat(name,col,metal=0):
 m=bpy.data.materials.new(name);m.diffuse_color=(*col,1);m.use_nodes=True
 p=next(n for n in m.node_tree.nodes if n.type=='BSDF_PRINCIPLED');p.inputs['Base Color'].default_value=(*col,1);p.inputs['Roughness'].default_value=.65;p.inputs['Metallic'].default_value=metal
 return m
white=mat('Warm white walls',(.78,.79,.75));black=mat('Charcoal frames',(.035,.045,.048));wood=mat('Warm walnut',(.22,.105,.045));cream=mat('Cream upholstery',(.73,.68,.55));teal=mat('Muted teal cabinetry',(.20,.38,.38));steel=mat('Brushed lift steel',(.43,.47,.49),.7);dark=mat('Dark carpet',(.09,.10,.10));green=mat('Exit green',(.03,.45,.19));gold=mat('Wicker pendants',(.56,.32,.10));red=mat('RORZE red',(.45,.025,.04))
carpet=mat('Linear grey carpet',(.43,.45,.41))
n=carpet.node_tree.nodes;l=carpet.node_tree.links;p=next(x for x in n if x.type=='BSDF_PRINCIPLED')
t=n.new('ShaderNodeTexWave');t.wave_type='BANDS';t.bands_direction='X';t.inputs['Scale'].default_value=160;t.inputs['Distortion'].default_value=3
r=n.new('ShaderNodeValToRGB');r.color_ramp.elements[0].color=(.23,.25,.22,1);r.color_ramp.elements[1].color=(.57,.58,.52,1);l.new(t.outputs['Color'],r.inputs[0]);l.new(r.outputs[0],p.inputs['Base Color'])
glass=mat('Blue grey glazing',(.32,.53,.60));p=next(x for x in glass.node_tree.nodes if x.type=='BSDF_PRINCIPLED');p.inputs['Transmission Weight'].default_value=.5;p.inputs['Roughness'].default_value=.16
def box(name,loc,size,m,c='01_Architecture',collision=True):
 bpy.ops.mesh.primitive_cube_add(size=1,location=loc);o=bpy.context.object;o.name=name;o.dimensions=size;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);o.data.materials.append(m);move(o,c);o['collision_candidate']=collision;return o
def cyl(name,loc,rad,depth,m,c='03_Pantry_Lounge'):
 bpy.ops.mesh.primitive_cylinder_add(vertices=20,radius=rad,depth=depth,location=loc);o=bpy.context.object;o.name=name;o.data.materials.append(m);move(o,c);o['collision_candidate']=True;return o
def text(body,loc,size=.3,m=black,rot=(0,0,0),c='04_Details'):
 bpy.ops.object.text_add(location=loc,rotation=rot);o=bpy.context.object;o.name='Label_'+body;o.data.body=body;o.data.size=size;o.data.extrude=.001;o.data.materials.append(m);move(o,c);return o
def wall(name,a,b,height=2.9):
 x,y=a;xx,yy=b;return box(name,((x+xx)/2,(y+yy)/2,height/2),(abs(xx-x) or .14,abs(yy-y) or .14,height),white)
def door_y(name,x,y,w=1,closed=True):
 # opening in wall parallel to Y: side jambs and header, optional leaf
 for yy in [y-w/2-.04,y+w/2+.04]:box(name+'_jamb',(x,yy,1.1),(.19,.07,2.2),black)
 box(name+'_header',(x,y,2.25),(.19,w+.15,.15),black)
 if closed:
  box(name+'_leaf',(x,y,1.08),(.06,w-.08,2.16),black)
  box(name+'_vision',(x+.037,y,1.4),(.012,.18,1.05),glass,'04_Details')
  box(name+'_handle',(x+.08,y-w*.32,1),(.09,.16,.025),steel,'04_Details')
def glasswall(x,y1,y2):
 for y in [y1+i*1.5 for i in range(int((y2-y1)/1.5)+1)]:box('Office_glazing_mullion',(x,y,1.45),(.07,.06,2.9),black,'02_Glass_Office')
 box('Office_glass',(x,(y1+y2)/2,1.45),(.025,y2-y1,2.82),glass,'02_Glass_Office')
 for z in [.05,2.85]:box('Glazing_rail',(x,(y1+y2)/2,z),(.08,y2-y1,.07),black,'02_Glass_Office')
# A provisional connected floor plan, metres, Z up. Main circulation goes north (+Y).
box('Main_corridor_floor',(0,2,-.1),(2.6,22,.2),carpet)
box('Lift_lobby_floor',(2.6,-7,-.1),(2.6,4,.2),carpet)
box('Office_floor',(-5.4,1,-.1),(8.2,20,.2),dark)
box('Pantry_wood_floor',(5.9,8,-.1),(9.2,10,.2),wood)
box('Service_wing_floor',(2.6,-1,-.1),(2.6,8,.2),carpet)
wall('Office_west',(-9.5,-9),(-9.5,11));wall('Office_south',(-9.5,-9),(-1.3,-9));wall('Office_north',(-9.5,11),(-1.3,11))
glasswall(-1.3,-9,1.5);glasswall(-1.3,2.7,11);door_y('Office_open_entry',-1.3,2.1,1.2,False)
wall('Corridor_south',(-1.3,-9),(3.9,-9));wall('Lobby_east',(3.9,-9),(3.9,-5))
wall('Lobby_return',(1.3,-5),(3.9,-5));wall('Service_east',(3.9,-5),(3.9,3));wall('Service_north',(1.3,3),(3.9,3))
for y1,y2 in [(-5,-3.7),(-2.6,-.8),(.3,3)]:wall('Service_corridor_wall',(1.3,y1),(1.3,y2))
door_y('Meeting_room',1.3,-3.15,1.1);door_y('WC',1.3,-.25,1.1)
wall('Corridor_north',(-1.3,13),(1.3,13));door_y('Emergency_exit',1.3,11.7,1.05)
wall('Pantry_north',(1.3,13),(10.5,13));wall('Pantry_south',(1.3,3),(10.5,3))
# Panoramic facade with blinds; lounge open to main corridor.
for y in [3+i*1.25 for i in range(9)]:box('Window_mullion',(10.5,y,1.55),(.09,.055,3.1),white)
box('Facade_glass',(10.5,8,1.55),(.035,10,3.0),glass)
for y in [3.625+i*1.25 for i in range(8)]:box('Roller_blind',(10.44,y,2.37),(.035,1.19,1.22),mat('Blind_'+str(y),(.58,.62,.61)),'04_Details')
# Elevator at lobby end, visible stainless split doors.
box('Lift_surround',(3.80,-7,1.45),(.22,2.05,2.9),white)
for yy in [-7.43,-6.57]:box('Lift_door',(3.66,yy,1.13),(.05,.84,2.26),steel,'04_Details')
box('Lift_split',(3.62,-7,1.14),(.03,.015,2.25),black,'04_Details')
box('Lift_mat',(2.8,-7,.015),(1.6,2.0,.03),dark,'04_Details')
box('Lift_call_panel',(3.62,-5.95,1.15),(.035,.12,.3),steel,'04_Details')
text('RORZE',(3.68,-8.62,1.7),.25,red,(math.pi/2,0,-math.pi/2))
# Simple office desks and monitors visible behind the glass.
for x in [-7.7,-4.7]:
 for y in [-6,-2,2,6,9]:
  box('Office_desk',(x,y,.74),(2.0,1.0,.07),white,'02_Glass_Office')
  for dx in [-.85,.85]:box('Desk_support',(x+dx,y,.36),(.05,.8,.72),steel,'02_Glass_Office')
  box('Monitor',(x,y+.25,1.08),(.65,.06,.4),black,'02_Glass_Office')
  box('Monitor_stand',(x,y+.25,.87),(.06,.06,.22),black,'02_Glass_Office')
  box('Task_chair_seat',(x,y-.85,.46),(.5,.5,.1),black,'02_Glass_Office')
  box('Task_chair_back',(x,y-1.08,.78),(.5,.08,.58),black,'02_Glass_Office')
  cyl('Chair_stem',(x,y-.85,.23),.06,.44,steel,'02_Glass_Office')
def chair(x,y,angle):
 # local chair axis faces +Y
 def part(n,dx,dy,z,sz,m):
  xx=x+dx*math.cos(angle)-dy*math.sin(angle);yy=y+dx*math.sin(angle)+dy*math.cos(angle)
  o=box(n,(xx,yy,z),sz,m,'03_Pantry_Lounge');o.rotation_euler.z=angle
 part('Lounge_seat',0,0,.45,(.6,.57,.13),cream)
 part('Lounge_back',0,-.25,.76,(.6,.11,.57),cream)
 for dx in [-.27,.27]:
  part('Chair_arm',dx,0,.66,(.07,.55,.13),cream)
  for dy in [-.21,.21]:part('Chair_leg',dx,dy,.22,(.035,.035,.44),black)
for x,y in [(4.2,6),(7.6,6),(4.2,9.7),(7.6,9.7)]:
 cyl('Round_table',(x,y,.73),.62,.055,white);cyl('Table_pedestal',(x,y,.37),.055,.7,black);cyl('Table_base',(x,y,.025),.32,.045,black)
 for a in [0,math.pi/2,math.pi,3*math.pi/2]:chair(x+1.04*math.cos(a),y+1.04*math.sin(a),a+math.pi/2)
# Teal coffee counter at south side, stools and equipment.
box('Coffee_counter',(6.4,3.65,.51),(5.5,.9,1.02),teal,'03_Pantry_Lounge')
box('Countertop',(6.4,3.65,1.05),(5.7,1.03,.09),white,'03_Pantry_Lounge')
for x in [4.6,5.7,6.8,7.9]:
 cyl('Bar_stool',(x,4.58,.73),.22,.07,wood);cyl('Stool_leg',(x,4.58,.36),.035,.7,black)
box('Coffee_machine',(7.8,3.6,1.32),(.65,.46,.46),black,'03_Pantry_Lounge')
for x in [5.0,5.3,5.6]:cyl('Cup',(x,3.6,1.17),.07,.15,white)
# Black sofa and open cubby shelving at far side.
box('Sofa_base',(4.3,12.25,.3),(3.0,.85,.4),black,'03_Pantry_Lounge')
box('Sofa_back',(4.3,12.64,.7),(3.0,.18,.75),black,'03_Pantry_Lounge')
for x in [2.9,5.7]:box('Sofa_arm',(x,12.25,.59),(.18,.85,.4),black,'03_Pantry_Lounge')
for z in [.15,.72,1.29,1.86,2.43]:box('Shelf_horizontal',(7.8,12.76,z),(3.6,.34,.045),black,'03_Pantry_Lounge')
for x in [6,6.6,7.2,7.8,8.4,9,9.6]:box('Shelf_vertical',(x,12.76,1.29),(.045,.34,2.35),black,'03_Pantry_Lounge')
for x,z in [(6.3,1),(7.5,2.15),(8.1,.43),(9.3,1.57)]:box('Cubby_wood_back',(x,12.94,z),(.55,.035,.51),gold,'03_Pantry_Lounge')
# Ceiling is in an independent collection, off for the review cutaway.
box('Corridor_ceiling',(0,2,2.97),(2.6,22,.1),white,'05_Ceiling_Toggle')
for y in range(-8,14,2):box('LED_panel',(0,y,2.89),(.3,1.05,.035),white,'05_Ceiling_Toggle')
for x in [1.7+i*.22 for i in range(40)]:box('Walnut_ceiling_slat',(x,8,2.94),(.075,9.7,.16),wood,'05_Ceiling_Toggle')
for x,y in [(4.2,6),(7.6,6),(4.2,9.7),(7.6,9.7)]:
 cyl('Pendant_cord',(x,y,2.68),.012,.5,black,'05_Ceiling_Toggle')
 bpy.ops.mesh.primitive_uv_sphere_add(segments=20,ring_count=10,radius=1,location=(x,y,2.35));o=bpy.context.object;o.name='Wicker_pendant';o.scale=(.45,.45,.22);o.data.materials.append(gold);move(o,'05_Ceiling_Toggle')
collections['05_Ceiling_Toggle'].hide_render=True
collections['05_Ceiling_Toggle'].hide_viewport=True
# Skirting boards along key walls.
for x,y,dx,dy in [(-9.4,1,.035,20),(1.2,-1,.035,8),(0,-8.9,2.6,.035),(5.9,12.9,9.2,.035)]:box('Black_skirting',(x,y,.065),(dx,dy,.13),black,'04_Details')
# Semantic markers are empty objects: no obstacle at spawn or waypoints.
for name,loc in [('G1_SPAWN',(0,-7.5,0)),('WP_01_LOBBY',(0,-5.8,0)),('WP_02_OFFICE_ENTRY',(0,2.1,0)),('WP_03_PANTRY',(2.2,8,0)),('WP_04_END',(0,11.5,0))]:
 o=bpy.data.objects.new(name,None);collections['06_Simulation_Markers'].objects.link(o);o.location=loc;o.empty_display_size=.3;o['note']='Planning marker only; not a robot or navigation solution'
# Review labels on floor, separated from simulation geometry.
for label,loc in [('LIFT LOBBY',(1.6,-8.5,.025)),('OFFICE',(-7,0,.025)),('PANTRY / LOUNGE',(3,11.1,.025))]:text(label,loc,.32,teal,c='07_Presentation')
def camera(name,pos,target,ortho=None):
 bpy.ops.object.camera_add(location=pos);o=bpy.context.object;o.name=name;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler();move(o,'07_Presentation')
 if ortho:o.data.type='ORTHO';o.data.ortho_scale=ortho
 else:o.data.lens=22
 return o
cam=camera('CAM_Overview',(26,-31,31),(0,2,0),34);s.camera=cam
camera('CAM_Corridor',(0,-8,1.55),(0,8,1.5));camera('CAM_Pantry',(1.7,4.5,1.6),(7,10,1.25));camera('CAM_Top',(0,2,35),(0,2,0),29)
s.world=bpy.data.worlds.new('Soft daylight');s.world.use_nodes=True
next(n for n in s.world.node_tree.nodes if n.type=='BACKGROUND').inputs['Color'].default_value=(.65,.72,.8,1)
next(n for n in s.world.node_tree.nodes if n.type=='BACKGROUND').inputs['Strength'].default_value=.45
for name,pos,power,size in [('Key',(2,-2,18),2600,14),('Fill',(-9,8,13),1800,10)]:
 bpy.ops.object.light_add(type='AREA',location=pos);o=bpy.context.object;o.name=name;o.data.energy=power;o.data.shape='DISK';o.data.size=size;move(o,'07_Presentation')
try:s.render.engine='CYCLES'
except TypeError:pass
s.cycles.samples=24;s.cycles.use_denoising=True
s.render.resolution_x=1500;s.render.resolution_y=1200;s.render.resolution_percentage=100
s.render.image_settings.file_format='PNG'
s['project_note']='Photo-based provisional blockout from 19 supplied photos. Dimensions and connectivity are estimated, not survey-grade. No robot model or physics integration yet.'
s['ground_z']=0.0
for a in bpy.context.screen.areas:
 if a.type=='VIEW_3D':
  a.spaces.active.region_3d.view_distance=36;a.spaces.active.region_3d.view_location=(0,2,0)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT,'company_map_v01.blend'))
s.render.filepath=os.path.join(OUT,'overview.png');bpy.ops.render.render(write_still=True)
s.camera=bpy.data.objects['CAM_Top'];s.render.filepath=os.path.join(OUT,'floorplan.png');bpy.ops.render.render(write_still=True)
s.camera=cam
print('MAP_COMPLETE',len(s.objects))
