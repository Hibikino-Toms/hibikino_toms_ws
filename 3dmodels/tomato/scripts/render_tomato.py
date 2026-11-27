import bpy, json, math
from pathlib import Path
from mathutils import Vector
ROOT=Path('/workspace/scratch/a344aa86d2c5');OUT=ROOT/'output';WORK=ROOT/'work'
P=json.loads((OUT/'tomato_truss_R1_parameters.json').read_text());data=json.loads((OUT/'tomato_truss_R1_mesh.json').read_text())
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
scene=bpy.context.scene;scene.unit_settings.system='METRIC';scene.unit_settings.scale_length=1
collection=bpy.data.collections.new('Tomato truss R1');scene.collection.children.link(collection)
materials={}
for item in data:
 key=tuple(item['color'])
 if key not in materials:
  mat=bpy.data.materials.new('Fruit' if '_fruit' in item['name'] else 'Stem green');mat.diffuse_color=(*key,1);mat.use_nodes=True
  p=mat.node_tree.nodes.get('Principled BSDF');p.inputs['Base Color'].default_value=(*key,1);p.inputs['Roughness'].default_value=.29 if '_fruit' in item['name'] else .6
  if '_fruit' in item['name']:
   p.inputs['Coat Weight'].default_value=.16;p.inputs['Coat Roughness'].default_value=.3
  materials[key]=mat
 mesh=bpy.data.meshes.new(item['name']);mesh.from_pydata([[c*.001 for c in v] for v in item['vertices']],[],item['faces']);mesh.update()
 obj=bpy.data.objects.new(item['name'],mesh);collection.objects.link(obj);mesh.materials.append(materials[key])
 for poly in mesh.polygons:poly.use_smooth=True
 obj['component_id']=item['name'];obj['source']='Estimated from user photographs; R1'
# export scene model only in glTF standard units (metres)
bpy.ops.object.select_all(action='DESELECT')
for obj in collection.objects:obj.select_set(True)
bpy.ops.export_scene.gltf(filepath=str(OUT/'tomato_truss_R1.glb'),use_selection=True,export_yup=True,export_extras=True)
scene.world.color=(.7,.7,.7);scene.world.use_nodes=True;scene.world.node_tree.nodes['Background'].inputs[0].default_value=(.8,.84,.9,1);scene.world.node_tree.nodes['Background'].inputs[1].default_value=.5
bpy.ops.mesh.primitive_plane_add(size=200,location=(0,0,-.002));floor=bpy.context.object;floor.name='Render floor';mat=bpy.data.materials.new('Off white');mat.diffuse_color=(.82,.83,.79,1);floor.data.materials.append(mat)
def light(name,loc,power,size):
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size;ob=bpy.data.objects.new(name,d);scene.collection.objects.link(ob);ob.location=loc;ob.rotation_euler=(Vector((-.04,-.02,.04))-ob.location).to_track_quat('-Z','Y').to_euler()
light('Key',(.05,-.18,.30),7,.24);light('Fill',(-.22,-.02,.18),4,.20);light('Rim',(.07,.19,.24),5,.16)
bpy.ops.object.camera_add();cam=bpy.context.object;scene.camera=cam
scene.render.engine='CYCLES';scene.cycles.samples=48;scene.cycles.use_denoising=False
scene.render.image_settings.file_format='PNG';scene.render.resolution_percentage=100
scene.view_settings.view_transform='AgX';scene.view_settings.exposure=-3.0;scene.render.film_transparent=False
bounds=P['bounds'];center=Vector([(bounds['min'][i]+bounds['max'][i])*.0005 for i in range(3)])
def render(name,pos,target,scale,w=1400,h=1000,top=False,stems=False):
 cam.location=pos;cam.rotation_euler=(Vector(target)-cam.location).to_track_quat('-Z','Y').to_euler()
 if top:cam.rotation_euler=(0,0,0)
 cam.data.type='ORTHO';cam.data.ortho_scale=scale
 scene.render.resolution_x=w;scene.render.resolution_y=h;scene.render.filepath=str(WORK/(name+'.png'))
 floor.hide_render=name!='hero'
 scene.render.film_transparent=name!='hero'
 for ob in collection.objects:ob.hide_render=stems and ob.name.endswith('_fruit')
 bpy.ops.render.render(write_still=True)
render('hero',(.21,-.29,.24),center+Vector((0,0,-.012)),.205,1800,1350)
render('top',(center.x,center.y,.4),center,.215,1400,1050,top=True)
render('front',(center.x,-.4,center.z),center,.215,1400,900)
render('right',(.4,center.y,center.z),center,.170,1200,1000)
render('stems_iso',(.19,-.26,.24),center,.20,1500,1050,stems=True)
render('stems_top',(center.x,center.y,.4),center,.215,1400,1050,top=True,stems=True)
for ob in collection.objects:ob.hide_render=False
floor.hide_render=False
cam.location=(.21,-.29,.24);cam.rotation_euler=(center+Vector((0,0,-.012))-cam.location).to_track_quat('-Z','Y').to_euler();cam.data.ortho_scale=.205
scene.render.film_transparent=False
bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'tomato_truss_R1.blend'))
(WORK/'render_projection.json').write_text(json.dumps({'center_mm':list(center*1000),'top_scale_mm':215,'front_scale_mm':215,'right_scale_mm':170}))
