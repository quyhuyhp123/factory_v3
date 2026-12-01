from pathlib import Path
import bpy, os
root=str(Path(__file__).resolve().parents[1] / 'output')
bpy.ops.wm.open_mainfile(filepath=os.path.join(root,'company_map_v01.blend'))
s=bpy.context.scene
for a in bpy.context.screen.areas:
 if a.type=='VIEW_3D':
  a.spaces.active.region_3d.view_perspective='CAMERA'
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(root,'company_map_v01.blend'))
s.camera=bpy.data.objects['CAM_Pantry']
bpy.data.collections['05_Ceiling_Toggle'].hide_render=False
s.render.resolution_x=1400;s.render.resolution_y=950
s.render.filepath=os.path.join(root,'pantry_view.png')
bpy.ops.render.render(write_still=True)
