"""Offline time association and collision-clearance evidence."""
import numpy as np


def moving_clearance(robot, obstacle, robot_radius=.25, obstacle_radius=.20,
                     max_gap_ns=100_000_000):
    # Keep integer timestamps; do not convert epoch ns to floating point.
    if len(robot)<2 or len(obstacle)<2:
        raise ValueError("Insufficient measured trajectories")
    rt=np.array([r[0] for r in robot],dtype=np.int64)
    ot=np.array([r[0] for r in obstacle],dtype=np.int64)
    rp=np.asarray([r[1:3] for r in robot],dtype=float)
    op=np.asarray([r[1:3] for r in obstacle],dtype=float)
    if np.any(np.diff(rt)<=0) or np.any(np.diff(ot)<=0):
        raise ValueError("Non-monotonic measured trajectory")
    if not np.isfinite(rp).all() or not np.isfinite(op).all():
        raise ValueError("Non-finite measured trajectory")
    indices=np.searchsorted(ot,rt,side="left")
    distances=[]
    for i,j in enumerate(indices):
        if j<len(ot) and ot[j]==rt[i]:
            p=op[j]
        elif 0<j<len(ot) and ot[j]-ot[j-1]<=max_gap_ns:
            a=(int(rt[i])-int(ot[j-1]))/(int(ot[j])-int(ot[j-1]))
            p=(1-a)*op[j-1]+a*op[j]
        else:
            continue
        distances.append(float(np.linalg.norm(rp[i]-p)))
    if not distances:
        raise ValueError("No timestamp-matched measurements")
    minimum=min(distances)
    return {"associated_samples":len(distances),
            "association_fraction":len(distances)/len(rt),
            "min_center_distance_m":minimum,
            "min_sampled_clearance_m":minimum-robot_radius-obstacle_radius,
            "obstacle_displacement_m":float(np.linalg.norm(op[-1]-op[0])),
            "obstacle_y_span_m":float(np.ptp(op[:,1])),
            "obstacle_x_span_m":float(np.ptp(op[:,0])),
            "obstacle_crossed_y_zero":bool(op[:,1].min()<-.1 and op[:,1].max()>.1)}
