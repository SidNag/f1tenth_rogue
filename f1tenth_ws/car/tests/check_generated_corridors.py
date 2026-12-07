"""Independent procedural planning checks; no real-map points or motor control.

Raycast noisy LiDAR against generated wall segments. Check every proposed moving
path against complete wall segments using an analytic bicycle path and segment /
rectangle intersections, independently of the planner's sampled-point checker.
This does not simulate motor startup, traction, delays or real-world steering.
"""
from itertools import product
import sys
import json
import math
from pathlib import Path
import time
from unittest.mock import patch
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from rogue_mapping_car.mapping_controller import MappingController

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 73421
rng = np.random.default_rng(seed)

def walls(width, shape, heading, offset, opening):
    x = np.linspace(-1., 4., 101)
    curve = np.zeros_like(x)
    if shape == 'left': curve = .08*x*x
    if shape == 'right': curve = -.08*x*x
    if shape == 's_left': curve = .12*np.sin(1.4*x)
    if shape == 's_right': curve = -.12*np.sin(1.4*x)
    y = offset + math.tan(heading)*x + curve
    derivative = np.gradient(y, x)
    tangent_norm = np.sqrt(1+derivative**2)
    normal = np.column_stack((-derivative/tangent_norm, 1/tangent_norm))
    center = np.column_stack((x,y))
    half = width*(1+.04*np.sin(.9*x))/2
    segments = []
    for side,name in [(1,'left'),(-1,'right')]:
        boundary = center + side*half[:,None]*normal
        for i in range(len(x)-1):
            if opening == name and .25 < (x[i]+x[i+1])/2 < 1.6: continue
            segments.append([boundary[i],boundary[i+1]])
    return np.asarray(segments), x, y, half

def lidar(segments):
    origin = np.array([.27,0.])
    angles = np.linspace(-3*math.pi/4,3*math.pi/4,361)
    d = np.column_stack((np.cos(angles),np.sin(angles)))
    q = segments[:,0]-origin
    s = segments[:,1]-segments[:,0]
    denominator = d[:,0,None]*s[None,:,1]-d[:,1,None]*s[None,:,0]
    denominator = np.where(abs(denominator)<1e-10,np.nan,denominator)
    t = (q[:,0]*s[:,1]-q[:,1]*s[:,0])[None,:]/denominator
    u = (q[None,:,0]*d[:,None,1]-q[None,:,1]*d[:,None,0])/denominator
    valid = (t>.02)&(t<4.)&(u>=0)&(u<=1)
    ranges = np.min(np.where(valid,t,np.inf),axis=1)
    keep = np.isfinite(ranges)&(rng.random(len(ranges))>.03)
    ranges = ranges[keep]+rng.normal(0,.003,keep.sum())
    return origin+ranges[:,None]*d[keep]

def intersects_vehicle(segments, x, y, yaw):
    c,s = math.cos(yaw),math.sin(yaw)
    rotation = np.array([[c,s],[-s,c]])
    p = (segments[:,0]-[x,y])@rotation.T
    delta = (segments[:,1]-segments[:,0])@rotation.T
    lower = np.zeros(len(segments)); upper=np.ones(len(segments))
    possible=np.ones(len(segments),dtype=bool)
    for axis,half in [(0,.58/2),(1,.31/2)]:
        parallel=abs(delta[:,axis])<1e-12
        possible &= ~(parallel & (abs(p[:,axis])>half))
        divisor=np.where(parallel,1.,delta[:,axis])
        a=(-half-p[:,axis])/divisor; b=(half-p[:,axis])/divisor
        lower=np.maximum(lower,np.where(parallel,-np.inf,np.minimum(a,b)))
        upper=np.minimum(upper,np.where(parallel,np.inf,np.maximum(a,b)))
    return bool(np.any(possible & (lower<=upper)))

def independent_path_clear(segments, steer):
    curvature=math.tan(steer)/.34
    end=(0.,0.)
    for distance in np.linspace(0.,1.2,61):
        yaw=curvature*distance
        if abs(curvature)<1e-9: x,y=distance,0.
        else: x,y=math.sin(yaw)/curvature,(1-math.cos(yaw))/curvature
        if intersects_vehicle(segments,x,y,yaw): return False,(x,y)
        end=(x,y)
    return True,end

rclpy.init(args=['--ros-args','-r','__node:=generated_corridor_check',
                 '-p','shadow_mode:=true','-p','wall_follow_side:=corridor'])
n=MappingController();n.destroy_timer(next(n.timers))
n.record_blockage=lambda points,reason:None
original_drive=n.drive
results=[]
try:
    for index,(width,shape,opening,offset_sign) in enumerate(product(
            [.7,1.,1.3],['straight','left','right','s_left','s_right'],
            ['none','left','right'],[-1,1])):
        heading=float(rng.uniform(-.1,.1)); offset=.03*offset_sign
        segments,x,y,half=walls(width,shape,heading,offset,opening)
        baseline,_,_,_=walls(width,shape,heading,offset,'none')
        points=lidar(segments)
        n.last_steer=0.;n.steering_settle_until=0.
        n.wall_reference_distance=None;n.corridor_last_tangent=None
        n.update_wall_guidance(lidar(baseline))
        n.cancel_startup_boost();n.startup_boost_pending=True
        n.scan=LaserScan();n.scan_to_points=lambda scan,points=points:points
        commands=[]
        def capture(speed,steer,**kwargs):
            commands.append((speed,steer));original_drive(speed,steer,**kwargs)
        n.drive=capture
        status='stopped';steer=None
        with patch('rogue_mapping_car.mapping_controller.time.monotonic') as clock:
            for tick in range(14):
                now=100+tick*.05;clock.return_value=now;n.last_scan_time=now
                n.scan.header.stamp=n.get_clock().now().to_msg()
                n.control_loop()
                speed,steer=commands[-1]
                if speed<=0: continue
                clear,endpoint=independent_path_clear(segments,steer)
                if not clear: status='collision';break
                ex,ey=endpoint
                error=abs(ey-float(np.interp(ex,x,y)))
                if error>float(np.interp(ex,x,half))-.31/2:
                    status='left_intended_corridor';break
                status='progress';break
        results.append(dict(case=index,width=width,shape=shape,opening=opening,
                            offset=offset,heading=heading,status=status,steer=steer))
    counts={s:sum(r['status']==s for r in results)
            for s in ['progress','stopped','collision','left_intended_corridor']}
    output=Path('car/runtime/logs/generated_corridor_results_' + str(seed) + '.json')
    output.write_text(json.dumps(dict(seed=seed,counts=counts,cases=results),indent=2))
    print('GENERATED_LAYOUTS',len(results),'RESULTS',counts,flush=True)
    for r in results:
        if r['status']!='progress':print('CASE_RESULT',r,flush=True)
    assert counts['collision']==0 and counts['left_intended_corridor']==0
    assert counts['stopped']==0, 'Some generated feasible corridors did not make progress'
finally:
    n.destroy_node();rclpy.shutdown()
