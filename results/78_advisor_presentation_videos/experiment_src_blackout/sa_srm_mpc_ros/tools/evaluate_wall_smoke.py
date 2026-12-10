#!/usr/bin/env python3
"""Audit a recorded wall smoke trial against its copied 1 m occupancy grid."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np


def occupied_boxes(rows):
    height, width = rows.shape
    return np.array([(col-width/2, height/2-row-1, col+1-width/2, height/2-row)
                     for row, col in np.argwhere(rows == 1)], dtype=float)


def point_segment_distance(points, a, b):
    points = np.asarray(points, dtype=float)
    delta = np.asarray(b) - a
    norm = float(delta @ delta)
    weight = np.clip((points-a) @ delta / norm, 0., 1.) if norm else np.zeros(points.shape[:-1])
    return np.linalg.norm(points - (a + weight[..., None]*delta), axis=-1)


def segment_box_distance(a, b, box):
    """Exact Euclidean distance between a line segment and a closed AABB."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    lo, hi = np.asarray(box[:2]), np.asarray(box[2:])
    delta = b-a
    first, last = 0., 1.
    intersects = True
    for axis in range(2):
        if abs(delta[axis]) < 1e-15:
            if a[axis] < lo[axis] or a[axis] > hi[axis]: intersects = False
        else:
            bounds = sorted(((lo[axis]-a[axis])/delta[axis], (hi[axis]-a[axis])/delta[axis]))
            first, last = max(first, bounds[0]), min(last, bounds[1])
    if intersects and first <= last: return 0.
    endpoint_distance = min(np.linalg.norm(np.maximum(np.maximum(lo-p, p-hi), 0.)) for p in (a,b))
    corners = np.array([[lo[0],lo[1]], [hi[0],lo[1]], [hi[0],hi[1]], [lo[0],hi[1]]])
    return min(float(endpoint_distance), float(np.min(point_segment_distance(corners,a,b))))


def exposed_edges(rows):
    height, width = rows.shape
    edges = []
    for r, c in np.argwhere(rows == 1):
        x, y = c-width/2, height/2-r-1
        for dr, dc, a, b in ((0,-1,(x,y),(x,y+1)), (0,1,(x+1,y),(x+1,y+1)),
                              (1,0,(x,y),(x+1,y)), (-1,0,(x,y+1),(x+1,y+1))):
            nr, nc = r+dr, c+dc
            if not 0 <= nr < height or not 0 <= nc < width or rows[nr,nc] == 0:
                edges.append((np.array(a),np.array(b)))
    return edges


def minimum_segment_box_distance(segments, boxes):
    """Vectorize the exact audit in bounded-size chunks of trajectory segments."""
    if not segments or len(boxes)==0:return None
    answer=float('inf');boxes=np.asarray(boxes,dtype=float)
    lo,hi=boxes[None,:,:2],boxes[None,:,2:]
    corners=np.stack((boxes[:,:2],boxes[:,[2,1]],boxes[:,2:],boxes[:,[0,3]]),axis=1)[None]
    for begin in range(0,len(segments),128):
        lines=np.asarray(segments[begin:begin+128],dtype=float)
        a,b=lines[:,0,None,:],lines[:,1,None,:];delta=b-a
        parallel=np.abs(delta)<1e-15;safe=np.where(parallel,1.,delta)
        t0,t1=(lo-a)/safe,(hi-a)/safe
        near=np.where(parallel,-np.inf,np.minimum(t0,t1));far=np.where(parallel,np.inf,np.maximum(t0,t1))
        outside=np.any(parallel & ((a<lo)|(a>hi)),axis=-1)
        intersects=(np.maximum(np.max(near,axis=-1),0.)<=np.minimum(np.min(far,axis=-1),1.)) & ~outside
        endpoints=np.minimum(np.linalg.norm(np.maximum(np.maximum(lo-a,a-hi),0.),axis=-1),
                             np.linalg.norm(np.maximum(np.maximum(lo-b,b-hi),0.),axis=-1))
        den=np.sum(delta*delta,axis=-1)[...,None]
        numerator=np.sum((corners-a[:,:,None,:])*delta[:,:,None,:],axis=-1)
        weights=np.clip(np.divide(numerator,den,out=np.zeros_like(numerator),where=den>0),0.,1.)
        corner_distance=np.min(np.linalg.norm(corners-(a[:,:,None,:]+weights[...,None]*delta[:,:,None,:]),axis=-1),axis=-1)
        distance=np.where(intersects,0.,np.minimum(endpoints,corner_distance))
        answer=min(answer,float(np.min(distance)))
    return answer


def percentile(values, q):
    return float(np.percentile(values,q)) if len(values) else None


def evaluate(directory):
    root = Path(directory)
    trial = json.loads((root/'trial.json').read_text())
    rows = np.loadtxt(root/'map.txt', dtype=int)
    data = [json.loads(line) for line in (root/'recording.jsonl').read_text().splitlines()]
    trace_path = root/'controller.jsonl'
    trace = [json.loads(line) for line in trace_path.read_text().splitlines()] if trace_path.exists() else []
    scenes = [r for r in data if r['type']=='scene']
    valid = [r for r in scenes if r.get('valid')]
    odom = sorted((r for r in data if r['type']=='odom'),key=lambda r:r['stamp'])
    raw = [r for r in data if r['type']=='raw']
    boxes, edges = occupied_boxes(rows), exposed_edges(rows)
    segments = [(a['position'],b['position']) for a,b in zip(odom,odom[1:]) if b['stamp']>a['stamp']]
    center_gap=minimum_segment_box_distance(segments,boxes)
    gap=center_gap-trial['robot_radius_m'] if center_gap is not None else None
    # Sample fitted segments, not just endpoints, so a line spanning a doorway
    # is not counted as accurate merely because its ends lie on real walls.
    residuals=[]
    for r in raw:
        for a,b in r.get('segment_endpoints',[]):
            points = np.linspace(a,b,max(2,int(np.ceil(np.linalg.norm(np.array(b)-a)/.1))+1))
            distances = np.min(np.array([point_segment_distance(points,x,y) for x,y in edges]),axis=0)
            residuals.extend(distances.tolist())
    results=[r for r in trace if r.get('event')=='result']
    times=[r['elapsed'] for r in results if isinstance(r.get('elapsed'),(int,float))]
    goal_stamps=[r['ros'] for r in trace if r.get('event')=='goal_reached']
    static_counts=[len(r.get('static_obstacles',[])) for r in valid]
    dynamic_counts=[len(r.get('obstacles',[])) for r in valid]
    selected_points=[(r['stamp'],r['position']) for r in odom]
    duration=selected_points[-1][0]-selected_points[0][0] if len(selected_points)>1 else None
    motion=[r['stamp'] for r in odom if np.linalg.norm(r['velocity'])>.025]
    motion_scenes=[r for r in scenes if motion and motion[0] <= r['stamp'] <= motion[-1]]
    return {
        'trial':trial['scene'], 'mode':trial['mode'], 'goal_reached':bool(goal_stamps),
        'goal_stamp':goal_stamps[0] if goal_stamps else None,
        'last_goal_distance_m':float(np.linalg.norm(np.array(odom[-1]['position'])-trial['goal'])) if odom else None,
        'odom_duration_sim_s':duration, 'motion_span_sim_s':motion[-1]-motion[0] if len(motion)>1 else None,
        'odom_samples':len(odom), 'raw_frames':len(raw), 'scene_frames':len(scenes),
        'valid_scene_fraction':len(valid)/len(scenes) if scenes else None,
        'valid_scene_fraction_motion':sum(bool(r.get('valid')) for r in motion_scenes)/len(motion_scenes) if motion_scenes else None,
        'invalid_reasons':dict(Counter(r.get('reason') for r in scenes if not r.get('valid'))),
        'static_count_p50':percentile(static_counts,50), 'static_count_max':max(static_counts,default=0),
        'dynamic_count_max':max(dynamic_counts,default=0),
        'static_roi_omitted_max':max((r.get('diagnostics',{}).get('static_roi_omitted',0) for r in valid),default=0),
        'static_capacity_omitted_max':max((r.get('diagnostics',{}).get('static_capacity_omitted',0) for r in valid),default=0),
        'truncated_fraction_valid':sum(bool(r.get('diagnostics',{}).get('truncated')) for r in valid)/len(valid) if valid else None,
        'visibility_complete_fraction_valid':sum(bool(r.get('visibility_complete')) for r in valid)/len(valid) if valid else None,
        'segment_map_residual_p95_m':percentile(residuals,95),
        'segment_map_residual_max_m':max(residuals,default=None),
        'minimum_wall_gap_estimate_m':gap,
        'solve_results':len(results), 'acceptance_fraction':sum(r.get('accepted') is True for r in results)/len(results) if results else None,
        'solve_p95_s':percentile(times,95), 'solve_max_s':max(times,default=None),
        'events':dict(Counter(r.get('event') for r in trace)),
        'limitations':[
            'Static wall-only profile disables circle conversion; it does not validate dynamic classification.',
            'Clearance uses a 0.3 m robot disc and piecewise-linear sampled odometry against ideal grid boxes.',
            'No contact sensor, pose uncertainty or intersample acceleration bound is included.',
            'Segment residual is distance to exposed grid edges; it does not establish all walls were detected.',
            'Visibility stays incomplete when any geometry is outside the configured local ROI.',
        ],
    }


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('directory',type=Path); args=p.parse_args()
    output=evaluate(args.directory)
    (args.directory/'summary.json').write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps(output,indent=2))


if __name__=='__main__': main()
