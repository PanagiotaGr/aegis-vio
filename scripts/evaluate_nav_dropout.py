"""Read the actual native MCAP and evaluate controlled VIO recovery."""
import argparse
import json
from pathlib import Path
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from aegis_vio.navigation.dropout_evidence import evaluate_dropout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    args = parser.parse_args()
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.run/"bag"),storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr","cdr"))
    topics={"/clock", "/aegis/visual_dropout", "/aegis/risk", "/aegis/visual_updates",
            "/cmd_vel", "/ground_truth/odom"}
    types={x.name:get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    if set(types)!=topics:
        raise RuntimeError(f"Missing recorded topics: {topics-set(types)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(topics)))
    clock=None
    dropout,risk,updates,commands,truth=[],[],[],[],[]
    while reader.has_next():
        topic,data,_=reader.read_next()
        msg=deserialize_message(data,types[topic])
        if topic=="/clock":
            t=msg.clock.sec*10**9+msg.clock.nanosec
            if clock is not None and t<clock:
                raise RuntimeError("Simulated clock went backwards")
            clock=t
        elif clock is not None:
            if topic=="/aegis/visual_dropout":
                dropout.append((clock,bool(msg.data)))
            elif topic=="/aegis/risk":
                risk.append((clock,float(msg.data)))
            elif topic=="/aegis/visual_updates":
                updates.append((clock,int(msg.data)))
            elif topic=="/cmd_vel":
                commands.append((clock,float(msg.linear.x),float(msg.angular.z)))
            elif topic=="/ground_truth/odom":
                p=msg.pose.pose.position
                t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                truth.append((t,float(p.x),float(p.y)))
    result=evaluate_dropout(dropout,risk,updates,commands,truth)
    result["evidence"]="native_mcap_clock_associated_receipt_and_reference_pose"
    result["counts"]={"dropout":len(dropout),"risk":len(risk),"updates":len(updates),
                      "commands":len(commands),"ground_truth":len(truth)}
    (args.run/"dropout_report.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(json.dumps(result,indent=2,allow_nan=False),flush=True)
    return 0 if result["passed"] else 1


if __name__=="__main__":
    sys.exit(main())
