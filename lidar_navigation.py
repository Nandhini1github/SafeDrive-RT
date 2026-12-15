"""Local vehicle motion and route planning from ordinary XYZI lidar returns."""
import math

import numpy as np
from scipy.spatial import cKDTree


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class ScanMotion:
    """Register consecutive scans on upright structure above traffic height."""
    def __init__(self, mount_x):
        self.mount_x = mount_x
        self.previous = None
        self.delta = np.zeros(2)
        self.dyaw = 0.0
        self.position = np.zeros(2)
        self.yaw = 0.0

    def update(self, points):
        # Transform bumper sensor points into vehicle coordinates.
        xy = points[(points[:, 2] > 2.0) & (points[:, 2] < 9), :2].copy()
        xy[:, 0] += self.mount_x
        _, indices = np.unique(np.floor(xy / .18).astype(int), axis=0, return_index=True)
        xy = xy[indices]
        if len(xy) < 60:
            raise RuntimeError("Insufficient static lidar structure for odometry")
        if self.previous is not None:
            tree = cKDTree(self.previous)
            # Point-to-line residuals constrain translation along nearby facades
            # even when the laser samples different points on a wall each frame.
            _, neighbors = tree.query(self.previous, k=9)
            patch = self.previous[neighbors]
            centered = patch - patch.mean(axis=1, keepdims=True)
            vals, axes = np.linalg.eigh(centered.transpose(0,2,1) @ centered)
            linear = vals[:,0] < .12 * vals[:,1]
            normals = axes[:,:,0]
            angle, shift = self.dyaw, self.delta.copy()
            for _ in range(10):
                turned = xy @ rotation(angle).T
                projected = turned + shift
                distances, idx = tree.query(projected)
                keep = (distances < 1.8) & linear[idx]
                n = normals[idx[keep]]
                residual = ((projected[keep]-self.previous[idx[keep]])*n).sum(axis=1)
                good = abs(residual)<max(.08,np.percentile(abs(residual),80))
                if good.sum()<40:
                    raise RuntimeError("Lost scan registration")
                dx,dy=turned[keep].T
                design=np.column_stack((n,-dy*n[:,0]+dx*n[:,1]))
                change=np.linalg.lstsq(design[good],-residual[good],rcond=None)[0]
                shift+=change[:2]
                angle+=change[2]
                if np.linalg.norm(change)<.0003: break
            self.delta, self.dyaw = shift, angle
            self.position += rotation(self.yaw) @ shift
            self.yaw += angle
        self.previous = xy
        return np.linalg.norm(self.delta) / .1


def split_scan(points):
    # Estimate road pitch and roll each frame using nearby pavement returns.
    x,y,z = points.T
    near = (x > .6) & (x < 9) & (abs(y)<1.6) & (z < -.42) & (z > -1.6)
    if near.sum() < 30:
        raise RuntimeError("Insufficient pavement returns")
    a = np.column_stack((x[near], y[near], np.ones(near.sum())))
    plane = np.linalg.lstsq(a,z[near],rcond=None)[0]
    height = z - (plane[0]*x + plane[1]*y + plane[2])
    # Obstacle clearance is assessed in the swept corridor of the planned path.
    obstacle = (height>.23) & (height<2.1) & ~((x<.1)&(x> -5.2)&(abs(y)<1.15))
    return points[obstacle,:2], height


def right_turn(points, height, motion):
    # Locate the near edge of the cross street from ground returns in four
    # transverse slices. Unknown and raised cells cannot vote for road.
    x,y,_ = points.T
    edges=[]
    for side in (8,10,12,14):
        band = (abs(y-side)<1.0) & (height>-.35) & (height<.55)
        cells=[]
        for start in range(-7,24):
            cell=height[band & (x>=start) & (x<start+1)]
            cells.append(np.percentile(cell,25) if len(cell)>=3 else np.nan)
        # A local drop from sidewalk to roadway is robust to road camber
        # and avoids extrapolating the incoming road plane across the junction.
        for j in range(2,len(cells)-4):
            curb=np.array(cells[j-2:j])
            road=np.array(cells[j:j+5])
            if np.isfinite(curb).all() and np.isfinite(road).sum()>=3:
                if np.isfinite(road[0]) and np.min(curb)-road[0]>.085 and np.min(curb)-np.nanmedian(road)>.085:
                    edges.append(j-7)
                    break
    if len(edges)<2 or np.ptp(edges)>3:
        return None
    # Target the first right-hand lane inside the observed road edge.
    exit_x = np.median(edges) + 3.6 + motion.mount_x
    radius = np.clip(exit_x+1.35,5.3,8.0)
    lead = exit_x+1.35-radius
    if lead < -1.5 or lead>10:
        return None
    lead=max(0.,lead)
    t=np.linspace(0,math.pi/2,65)
    local=np.c_[lead-1.35+radius*np.sin(t),radius*(1-np.cos(t))]
    extension=np.c_[np.full(100,local[-1,0]),local[-1,1]+np.arange(1,101)*.5]
    approach=np.c_[np.arange(0,lead,.25)-1.35,np.zeros(len(np.arange(0,lead,.25)))]
    route=np.vstack((approach,local,extension))
    return route @ rotation(motion.yaw).T + motion.position


def left_turn(points, motion):
    """Locate the far edge of the cross street in lidar, then join its outbound lane."""
    x, y, z = points.T
    edges = []
    for side in (-8, -12, -16, -20):
        band = (abs(y - side) < 2) & (x > 7) & (x < 29) & (z > -1.8) & (z < -.5)
        if band.sum() < 15:
            continue
        floor = np.percentile(z[band], 12)
        pavement = x[band & (abs(z - floor) < .07)]
        if len(pavement) >= 10:
            edges.append(np.percentile(pavement, 98))
    if len(edges) < 3 or np.ptp(edges) > 5:
        return None
    # Transform the far road edge from bumper coordinates to vehicle coordinates
    # and leave half a lane between the new path and the far curb.
    exit_x = np.median(edges) + motion.mount_x - 1.75
    radius = 11.
    straight = exit_x + 1.35 - radius
    if not 1 < straight < 18:
        return None
    t = np.linspace(0, math.pi / 2, 80)
    arc = np.c_[straight - 1.35 + radius * np.sin(t), -radius * (1 - np.cos(t))]
    approach = np.arange(0, straight, .25)
    extension = np.c_[np.full(100, exit_x), -radius - np.arange(1,101) * .5]
    local = np.vstack((np.c_[approach - 1.35, np.zeros_like(approach)], arc, extension))
    return local @ rotation(motion.yaw).T + motion.position


def local_path(route,motion):
    # Follow the path from the rear axle for low-speed steering.
    local=(route-motion.position) @ rotation(motion.yaw)
    closest=np.argmin(np.linalg.norm(local-[-1.35,0.],axis=1))
    return local[closest:]


def steering(path):
    delta=path-[-1.35,0]
    idx=np.flatnonzero(np.linalg.norm(delta,axis=1)>=3.6)
    if not len(idx):
        raise RuntimeError("Lidar route exhausted")
    x,y=delta[idx[0]]
    return float(np.clip(math.atan2(2*2.88*y,x*x+y*y)/math.radians(35),-1,1))


def clearance(obstacles, path, horizon, width, mount_x):
    if path is None:
        x,y=obstacles.T
        valid=(x>.05)&(x<horizon)&(abs(y)<width)
        return (float(x[valid].min()), int(valid.sum())) if valid.any() else (50.,0)
    # Convert the sampled rear-axle path into a bumper path, accounting for
    # front overhang as the nose swings outward around the corner.
    tangent=np.gradient(path,axis=0)
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-5)
    bumper=path+(1.35+mount_x)*tangent-[mount_x,0.]
    along=np.r_[0,np.cumsum(np.linalg.norm(np.diff(bumper,axis=0),axis=1))]
    active=along<horizon
    if not len(obstacles): return 50.,0
    d,i=cKDTree(bumper[active]).query(obstacles)
    valid=(d<width)&(i>0)
    return (max(.05,float(along[i[valid]].min())),int(valid.sum())) if valid.any() else (50.,0)

