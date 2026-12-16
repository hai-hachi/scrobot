"""Virtual scene rasterization, independent of ROS."""
import math
from copy import deepcopy

def obstacle_positions(specs,sim_time,epochs):
    result=[]
    for i,spec in enumerate(specs):
        obj=deepcopy(spec)
        if spec["kind"]=="human":
            a,b=spec["point_a"],spec["point_b"]
            dx,dy=b["x"]-a["x"],b["y"]-a["y"]
            phase=(spec["speed_mps"]*max(0.,sim_time-epochs[i])/math.hypot(dx,dy))%2.
            f=phase if phase<=1 else 2.-phase
            f=.5*(1.-math.cos(math.pi*f))
            obj.update(x=a["x"]+f*dx,y=a["y"]+f*dy)
        result.append(obj)
    return result

def rasterize(base,width,height,resolution,origin_x,origin_y,objects):
    cells=list(base)
    half=resolution/2.
    for obj in objects:
        x,y=obj["x"],obj["y"]
        radius=obj["size"]/2. if obj["kind"]=="box" else .24
        for iy in range(max(0,math.floor((y-radius-origin_y)/resolution)),min(height-1,math.floor((y+radius-origin_y)/resolution))+1):
            dy=max(0.,abs(origin_y+(iy+.5)*resolution-y)-half)
            for ix in range(max(0,math.floor((x-radius-origin_x)/resolution)),min(width-1,math.floor((x+radius-origin_x)/resolution))+1):
                dx=max(0.,abs(origin_x+(ix+.5)*resolution-x)-half)
                if obj["kind"]=="box" or dx*dx+dy*dy<=radius*radius:
                    cells[iy*width+ix]=100
    return cells
