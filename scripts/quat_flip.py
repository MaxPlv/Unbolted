"""Frames where a keyed quaternion changes sign: motion blur swings the part half a turn there.

blender -b scene.blend --factory-startup -P scripts/quat_flip.py      (scene saved with why.py --out)
"""
import bpy
bad={}
for ob in bpy.data.objects:
    ad=ob.animation_data
    if not ad or not ad.action: continue
    q={}; hid={}
    for l in ad.action.layers:
        for st in l.strips:
            for bag in st.channelbags:
                for fc in bag.fcurves:
                    if fc.data_path=="rotation_quaternion": q[fc.array_index]=fc
                    if fc.data_path=="hide_render": hid=fc
    if len(q)<4: continue
    ks=[[k for k in q[i].keyframe_points] for i in range(4)]
    n=min(len(k) for k in ks)
    for j in range(n-1):
        d=sum(ks[i][j].co.y*ks[i][j+1].co.y for i in range(4))
        f=int(ks[0][j].co.x)
        if d<0 and ks[0][j].interpolation!="CONSTANT" and not (hid and hid.evaluate(f)>.5): bad.setdefault(f,[]).append(ob.name)
print("[flip]",len(bad),"frames"); 
for f in sorted(bad): print("[flip]",f,len(bad[f]),bad[f][:4])
