"""
Where the TCP actually stood at the start of every rollout bag: one row per bag with the fr3_link0 -> hsa_tcp pose at
the first second, plus the offset from the start_pose_ref in config/robots/fr3_hsa.yaml. Quantifies home repeatability.
Writes hardware/FR3/rollouts/start_pose_per_trial.csv. Needs the ROS workspaces sourced (see build_figure_data.py).
"""
import csv, glob, os, pathlib, yaml
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as R
import tf2_ros
from rclpy.time import Time
from rclpy.duration import Duration

HSA = pathlib.Path(os.path.expanduser('~/hsa-ws/HSA-UMI')); OUT = HSA / 'data/figure_data/hardware/FR3/rollouts/start_pose_per_trial.csv'
cfg = yaml.safe_load(open(HSA / 'ros2_ws/src/hsa_ros2/config/robots/fr3_hsa.yaml'))
ref = None
for node in cfg.values():
    p = node.get('ros__parameters', {}) if isinstance(node, dict) else {}
    if 'start_pose_ref' in p: ref = np.array(p['start_pose_ref'], float)
rows = []
for evaldir in sorted(glob.glob(str(HSA / 'data/key_in_hole/fr3_wrist_ee_cam/*/eval/*'))):
    for bag in sorted(glob.glob(evaldir + '/bags/r_*/metadata.yaml')):
        bag = pathlib.Path(bag).parent
        reader = rosbag2_py.SequentialReader(); reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in ('/tf', '/tf_static')}
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(types))); buf = tf2_ros.Buffer(cache_time=Duration(seconds=60)); t0 = None; pose = None
        while reader.has_next():
            topic, data, t_ns = reader.read_next(); msg = deserialize_message(data, types[topic]); t0 = t0 or t_ns
            for tr in msg.transforms: (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(tr, 'bag')
            if t_ns - t0 > 1.5e9:
                try:
                    tf = buf.lookup_transform('fr3_link0', 'hsa_tcp', Time(nanoseconds=t0 + int(1.0e9))); tr = tf.transform.translation; q = tf.transform.rotation
                    pose = np.array([tr.x, tr.y, tr.z]), R.from_quat([q.x, q.y, q.z, q.w]); break
                except Exception: continue
        if pose is None: continue
        p, r = pose; row = dict(eval=pathlib.Path(evaldir).name, bag=bag.name, x_m=round(p[0], 5), y_m=round(p[1], 5), z_m=round(p[2], 5), *(), **{f'rotvec_{k}': round(v, 5) for k, v in zip('xyz', r.as_rotvec())})
        if ref is not None:
            dp = (p - ref[:3]) * 1e3; dr = (R.from_rotvec(ref[3:]).inv() * r).as_rotvec(); row.update(dx_mm=round(dp[0], 1), dy_mm=round(dp[1], 1), dz_mm=round(dp[2], 1), dist_mm=round(float(np.linalg.norm(dp)), 1), dang_deg=round(float(np.degrees(np.linalg.norm(dr))), 2))
        rows.append(row); print(row, flush=True)
with open(OUT, 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print('wrote', OUT, len(rows))
