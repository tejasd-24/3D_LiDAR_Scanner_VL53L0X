import bpy
import bmesh
from mathutils import Vector

def create_object_from_coordinates(file_path):
    if 'Cube' in bpy.data.objects:
        bpy.data.objects['Cube'].select_set(True)
        bpy.ops.object.delete()
    
    mesh = bpy.data.meshes.new('PointCloud')
    bm = bmesh.new()
    
    vertices = []
    try:
        with open(file_path, 'r') as f:
            for line in f:
                coords = [float(x) for x in line.strip().split()]
                if len(coords) >= 3:
                    vertices.append(Vector((coords[0], coords[1], coords[2])))
    except Exception as e:
        print(f"Error reading file: {e}")
        return None
    
    for v in vertices:
        bm.verts.new(v)
    
    bm.verts.ensure_lookup_table()
    
    bmesh.ops.convex_hull(bm, input=bm.verts)
    
    bm.to_mesh(mesh)
    bm.free()
    
    obj = bpy.data.objects.new('PointObject', mesh)
    bpy.context.collection.objects.link(obj)
    
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    
    return obj

file_path = "File Location"
created_object = create_object_from_coordinates(file_path)
