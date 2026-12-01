import bpy
from pathlib import Path
root=Path(__file__).resolve().parents[1]
bpy.ops.object.select_all(action='DESELECT')
for obj in bpy.context.scene.objects:
 if obj.type=='MESH' and not obj.hide_get() and not any(c.hide_render for c in obj.users_collection):
  obj.select_set(True)
bpy.ops.wm.usd_export(filepath=str(root/'assets/office/map_v10.usdc'),selected_objects_only=True,root_prim_path='/Office')
