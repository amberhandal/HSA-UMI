"""Per-trial |F| time series (100 Hz, zeroed on the 2 s before the trial) from the rollout bags -> one CSV."""
import csv, datetime, zoneinfo, os, sys, numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
K="/home/amber-handal/hsa-ws/HSA-UMI/data/key_in_hole"; TZ=zoneinfo.ZoneInfo("America/Chicago")
TOPIC="/franka_robot_state_broadcaster/external_wrench_in_base_frame"
EVALS=[("rigid/v2/eval/v2f_best","rigid","rigid v2f_best"),("wrist/v1/eval/noarducam_ep030","wrist_extended","wrist noarducam_ep030")]
store=get_typestore(Stores.ROS2_HUMBLE); out=[]
for rel,cond,label in EVALS:
    rows=[r for r in csv.DictReader(open(f"{K}/{rel}/ledger.csv")) if r.get("started_at","").strip()]
    cache={}
    for r in rows:
        bag=r["bag"].strip(); bd=f"{K}/{rel}/bags/{bag}"
        if bag not in cache:
            print("reading",bd,flush=True); t=[];f=[]
            with Reader(bd) as rd:
                conns=[c for c in rd.connections if c.topic==TOPIC]
                for c,tn,raw in rd.messages(connections=conns):
                    m=store.deserialize_cdr(raw,c.msgtype); t.append(tn*1e-9); f.append((m.wrench.force.x,m.wrench.force.y,m.wrench.force.z))
            cache[bag]=(np.array(t),np.array(f))
        t,f=cache[bag]
        t0=datetime.datetime.strptime(r["started_at"],"%Y-%m-%d %H:%M:%S").replace(tzinfo=TZ).timestamp(); t1=t0+float(r["time_s"])
        pre=(t>=t0-2)&(t<t0); win=(t>=t0)&(t<=t1)
        if not win.any() or not pre.any(): print("  no window for trial",r["rollout"]); continue
        zero=np.median(f[pre],axis=0); mag=np.linalg.norm(f[win]-zero,axis=1); tt=t[win]-t0
        # resample to 100 Hz
        grid=np.arange(0,tt[-1],0.01); mg=np.interp(grid,tt,mag)
        for g,m in zip(grid,mg):
            out.append(dict(eval=label,condition=cond,rollout=int(r["rollout"]),outcome=r["outcome"],failure_code=r.get("failure_code",""),time_s=float(r["time_s"]),t_s=round(g,2),F_N=round(float(m),2)))
        print(f"  trial {r['rollout']:>2s} {r['outcome']:7s} {t1-t0:5.1f} s peak {mag.max():5.1f} N")
p="/home/amber-handal/hsa-ws/figure_data/hardware/rollout_force_timeseries_from_bags.csv"
with open(p,"w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=out[0].keys()); w.writeheader(); w.writerows(out)
print(len(out),"rows ->",p)
