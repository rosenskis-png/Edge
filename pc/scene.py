"""Run in a fresh Blender background process after exporting target/motion.csv."""
import bpy, csv, math, re
from mathutils import Vector, Matrix
from pathlib import Path
from math import sin, cos, radians
root = Path(__file__).resolve().parents[1]
assert bpy.app.background and not bpy.data.filepath, "Use a blank background process"
with (root/'target/motion.csv').open() as stream:
    rows = [list(map(float,row)) for row in list(csv.reader(stream))[1:]]
assert len(rows)==125 and all(len(r)==62 and all(map(math.isfinite,r)) and abs(r[0]-i/25)<.000668 for i,r in enumerate(rows,1))
html=(root/'descent/web/index.html').read_text(encoding='utf8')
offsets=list(map(float,re.search(r'const gates=\[([0-9.,]+)\]',html)[1].split(',')))
assert len(offsets)==22 and '32+25.5*i+1.5*sin(i*1.18)' in html and 'halfGate=3.25' in html
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene
s.unit_settings.system='METRIC'
s.render.fps=25
s.frame_end=len(rows)
s.render.resolution_x,s.render.resolution_y=1280,720
rot=Matrix.Rotation(radians(26),3,'Y')
def world(x,y,z):
    return rot @ Vector((x,y,z))
def material(name,color):
    m=bpy.data.materials.new(name)
    m.diffuse_color=(*color,1)
    return m
snow=material('Groomed',(.76,.87,1))
red=material('Vermilion',(.95,.03,.012))
blue=material('Cobalt',(.014,.13,.8))
ink=material('Carbon',(.012,.027,.05))
def mesh(name,points,faces,mat):
    data=bpy.data.meshes.new(name)
    data.from_pydata(points,[],faces)
    data.update()
    obj=bpy.data.objects.new(name,data)
    s.collection.objects.link(obj)
    obj.data.materials.append(mat)
    return obj
def block(name,x,y,z,a,b,c,mat):
    pts=[world(x+i*a/2,y+j*b/2,z+k*c/2) for k in (-1,1) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
    return mesh(name,pts,[(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)],mat)
block('Piste',300,0,-.1,640,58,.2,snow)
block('Finish',600,0,.006,.3,58,.012,red)
for i,off in enumerate(offsets):
    x=32+25.5*i+1.5*sin(i*1.18)
    center=(-1 if i%2 else 1)*(off+3.25)
    color=red if i%2 else blue
    for side in (-1,1):
        y=center+side*3.25
        block(f'Gate {i+1:02} pole {side}',x,y,1.125,.05,.05,2.25,color)
        block(f'Gate {i+1:02} flag {side}',x,y+side*.57,1.47,.035,1.16,.75,color)
# Export static visual geometry separately from the animated reference.
bpy.ops.export_scene.fbx(filepath=str(root/'target/Larkspur.fbx'),bake_anim=False,axis_forward='-Y',axis_up='Z',apply_unit_scale=True)
def deck(r,side):
    a=radians(r[1])
    for i in range(15):
        x,y,z,t=r[2+4*i:6+4*i]
        width=.045+.022*((i-7)/7)**2
        for d in (-width,width):
            yield world(x-sin(a)*(.14*side+d), y+cos(a)*(.14*side+d),
                        .039+max(0,z)+(.065 if i==14 else 0)+d*t)
for side in (-1,1):
    ski=mesh('Left' if side==1 else 'Right',list(deck(rows[0],side)),[(i,i+2,i+3,i+1) for i in range(0,28,2)],ink)
    ski.data.materials.append(red)
    for p in ski.data.polygons: p.material_index=int(p.index>=10 or p.index==1)
    ski.modifiers.new('Deck','SOLIDIFY').thickness=.012
    ski.shape_key_add(name='Basis')
    for j,r in enumerate(rows,1):
        k=ski.shape_key_add(name=f'Sample {j}')
        for pt,v in zip(k.data,deck(r,side)): pt.co=v
        for f,value in ((j-1,0),(j,1),(j+1,0)):
            k.value=value
            k.keyframe_insert('value',frame=f)
cam=bpy.data.objects.new('Follow',bpy.data.cameras.new('Lens'))
s.collection.objects.link(cam)
s.camera=cam
cam.data.lens=26
cam.data.clip_end=1200
cam.rotation_mode='QUATERNION'
for j,r in enumerate(rows,1):
    x,y=r[30:32]
    a=radians(r[1])
    cam.location=world(x-2*cos(a),y-2*sin(a),1.6)
    cam.rotation_quaternion=(world(x+.6*cos(a),y+.6*sin(a),0)-cam.location).to_track_quat('-Z','Y')
    for prop in ('location','rotation_quaternion'): cam.keyframe_insert(prop,frame=j)
s.frame_set(1)
s.render.engine='BLENDER_WORKBENCH'
s.display.shading.color_type='MATERIAL'
for area in bpy.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.region_3d.view_perspective='CAMERA'
        area.spaces.active.overlay.show_overlays=False
        area.spaces.active.shading.color_type='MATERIAL'
s.world=bpy.data.worlds.new('Sky')
s.world.color=(.36,.57,.82)
bpy.ops.wm.save_as_mainfile(filepath=str(root/'target/Larkspur.blend'))
