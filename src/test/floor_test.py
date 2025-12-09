import math
from collections import Counter
voxel=0.3
cnt_floor=Counter(); cnt_bug=Counter()
for line in open('/home/lrs/Projects/fastlivo-fmi/logs/temp/voxel_map_prior/build_voxel_feats_down_world.txt'):
    if not line.strip(): continue
    x,y,z,_=map(float,line.split())
    cnt_floor[(math.floor(x/voxel), math.floor(y/voxel), math.floor(z/voxel))]+=1
    t=[v/voxel for v in (x,y,z)]
    loc=[int(v-1) if v<0 else int(v) for v in t]
    cnt_bug[tuple(loc)]+=1
print("only_floor", set(cnt_floor)-set(cnt_bug))
print("only_bug", set(cnt_bug)-set(cnt_floor))
