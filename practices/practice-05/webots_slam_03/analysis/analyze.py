from pathlib import Path
import math
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import yaml
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from IPython.display import display

ROOT = Path.cwd().parent if Path.cwd().name == 'analysis' else Path.cwd()
if not (ROOT/'bags').exists():
    ROOT = Path('/home/ezh/practices_ws/src/practice-05/webots_slam_03')
OUT = ROOT/'analysis'

def stamp(msg):
    return msg.sec + msg.nanosec*1e-9

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def pose(p, q):
    return [p.x, p.y, yaw(q)]

def load_bag(folder):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types()}
    data = dict(gt=[], odom=[], correction=[])
    final_map = None
    counts = {}
    while reader.has_next():
        topic, raw, recorded = reader.read_next()
        counts[topic] = counts.get(topic, 0)+1
        if topic not in ['/tf', '/odom', '/map']:
            continue
        msg = deserialize_message(raw, types[topic])
        if topic == '/odom':
            data['odom'].append([stamp(msg.header.stamp), *pose(msg.pose.pose.position, msg.pose.pose.orientation)])
        elif topic == '/map':
            final_map = msg
        else:
            for tf in msg.transforms:
                key = None
                if tf.header.frame_id == 'world' and tf.child_frame_id == 'base_link_gt':
                    key = 'gt'
                elif tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                    key = 'correction'
                if key:
                    data[key].append([stamp(tf.header.stamp), *pose(tf.transform.translation, tf.transform.rotation)])
    for key, rows in data.items():
        a = np.array(rows)
        assert len(a)>10, (folder, key, len(a))
        a = a[np.argsort(a[:,0])]
        _, indices = np.unique(a[:,0], return_index=True)
        data[key] = a[indices]
    assert final_map is not None
    return data, final_map, counts

def interpolate(rows, times):
    return np.column_stack([np.interp(times, rows[:,0], rows[:,j] if j<3 else np.unwrap(rows[:,j])) for j in [1,2,3]])

def compose(a, b):
    c, s = np.cos(a[...,2]), np.sin(a[...,2])
    return np.stack([a[...,0]+c*b[...,0]-s*b[...,1], a[...,1]+s*b[...,0]+c*b[...,1], a[...,2]+b[...,2]], axis=-1)

meta = yaml.safe_load((ROOT/'maps/digits.yaml').read_text())
image = np.asarray(Image.open(ROOT/'maps'/meta['image']).convert('L'))
prob = (255-image)/255 if not meta.get('negate',0) else image/255
reference = np.full(image.shape, -1, dtype=int)
reference[prob>meta['occupied_thresh']] = 100
reference[prob<meta['free_thresh']] = 0
reference = np.flipud(reference)
height, width = reference.shape
row, col = np.indices(reference.shape)
res = meta['resolution']
# Exact reference cell centres in the global scene frame.
rx, ry = (col+.5)*res, (row+.5)*res
ox, oy, angle = meta['origin']
wx = ox+np.cos(angle)*rx-np.sin(angle)*ry
wy = oy+np.sin(angle)*rx+np.cos(angle)*ry
# SLAM map starts at the known robot start, x=2.5, yaw=pi/2.
map_x, map_y = wy, -(wx-2.5)

trajectory_rows, closure_rows, map_rows, maps = [], [], [], []
for experiment in range(1,5):
    data, grid, counts = load_bag(ROOT/'bags'/f'exp{experiment}')
    display(pd.DataFrame([counts], index=[f'exp{experiment}']))
    gt, od, corr = data['gt'], data['odom'], data['correction']
    start = max(gt[0,0],od[0,0],corr[0,0])
    end = min(gt[-1,0],od[-1,0],corr[-1,0])
    times = np.arange(start,end,.1)
    truth = interpolate(gt,times)
    odom = interpolate(od,times)
    correction = interpolate(corr,times)
    initial = np.array([2.5,0,math.pi/2])
    wheel = compose(initial,odom)
    slam = compose(initial,compose(correction,odom))
    progress = np.unwrap(np.arctan2(truth[:,1],truth[:,0]))
    progress -= progress[0]
    assert progress.max() >= 8*math.pi-.05, f'Incomplete run {experiment}'
    lap_indices = []
    for lap in range(1,5):
        candidates = np.flatnonzero(np.abs(progress-lap*2*math.pi)<.35)
        assert len(candidates), (experiment,lap)
        idx = candidates[np.argmin(np.linalg.norm(truth[candidates,:2]-truth[0,:2],axis=1))]
        lap_indices.append(idx)
        closure_rows.append(dict(experiment=experiment,lap=lap,time_s=times[idx],GT_return_m=np.linalg.norm(truth[idx,:2]-truth[0,:2]),odom_closure_m=np.linalg.norm(wheel[idx,:2]-truth[0,:2]),SLAM_closure_m=np.linalg.norm(slam[idx,:2]-truth[0,:2])))
    fig,axes = plt.subplots(2,1,figsize=(11,6),sharex=True)
    for name,estimate in [('Odometry',wheel),('SLAM',slam)]:
        position_error = np.linalg.norm(estimate[:,:2]-truth[:,:2],axis=1)
        angle_error = np.abs(np.arctan2(np.sin(estimate[:,2]-truth[:,2]),np.cos(estimate[:,2]-truth[:,2])))
        trajectory_rows.append(dict(experiment=experiment,estimate=name,ATE_RMSE_m=np.sqrt(np.mean(position_error**2)),yaw_RMSE_rad=np.sqrt(np.mean(angle_error**2))))
        axes[0].plot(times,position_error,label=name)
        axes[1].plot(times,angle_error,label=name)
    for ax in axes:
        for idx in lap_indices: ax.axvline(times[idx],color='gray',linestyle='--',alpha=.5)
        ax.grid(alpha=.3);ax.legend()
    axes[0].set_ylabel('Position error, m');axes[1].set_ylabel('Yaw error, rad')
    axes[1].set_xlabel('Simulation time, s');fig.suptitle(f'Experiment {experiment}')
    fig.tight_layout();fig.savefig(OUT/f'errors_exp{experiment}.png',dpi=150);plt.show()
    origin = grid.info.origin
    a = yaw(origin.orientation)
    dx,dy = map_x-origin.position.x,map_y-origin.position.y
    gx = np.floor((np.cos(a)*dx+np.sin(a)*dy)/grid.info.resolution).astype(int)
    gy = np.floor((-np.sin(a)*dx+np.cos(a)*dy)/grid.info.resolution).astype(int)
    inside = (gx>=0)&(gy>=0)&(gx<grid.info.width)&(gy<grid.info.height)
    aligned = np.full(reference.shape,-1,dtype=int)
    values = np.asarray(grid.data).reshape(grid.info.height,grid.info.width)
    aligned[inside] = values[gy[inside],gx[inside]]
    known = (aligned>=0)&((aligned<=25)|(aligned>=65))
    common = known & (reference>=0)
    occupied = aligned>=65
    ref_occ = reference>=65
    tp = np.count_nonzero(common&occupied&ref_occ)
    fp = np.count_nonzero(common&occupied&~ref_occ)
    fn = np.count_nonzero(common&~occupied&ref_occ)
    map_rows.append(dict(experiment=experiment,Coverage=np.mean(known),IoU=tp/(tp+fp+fn),TP=tp,FP=fp,FN=fn,final_map_time_s=stamp(grid.header.stamp)))
    maps.append(aligned)

trajectory = pd.DataFrame(trajectory_rows)
closure = pd.DataFrame(closure_rows)
metrics = pd.DataFrame(map_rows)
for name,table in [('trajectory_metrics',trajectory),('loop_closure',closure),('map_metrics',metrics)]:
    table.to_csv(OUT/f'{name}.csv',index=False);display(table.round(5))
fig,axes=plt.subplots(1,5,figsize=(20,5))
for ax,arr,label in zip(axes,[reference,*maps],['Reference','Exp 1','Exp 2','Exp 3','Exp 4']):
    display_map=np.where(arr<0,.5,np.where(arr>=65,0,1))
    ax.imshow(display_map,origin='lower',cmap='gray',vmin=0,vmax=1,extent=[ox,ox+width*res,oy,oy+height*res])
    ax.set_title(label);ax.set_xlabel('x, m');ax.set_ylabel('y, m')
fig.tight_layout();fig.savefig(OUT/'maps_comparison.png',dpi=180);plt.show()
print('All four runs contain four full GT laps. Metrics use fixed initial alignment and common simulation timestamps.')
