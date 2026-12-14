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
            "/cmd_vel", "/ground_truth/odom", "/aegis/visual_health"}
    types={x.name:get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    if set(types)!=topics:
        raise RuntimeError(f"Missing recorded topics: {topics-set(types)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(topics)))
    clock=None
    dropout,risk,updates,commands,truth=[],[],[],[],[]
    legacy_counts={"dropout":0,"risk":0,"updates":0}
    source_clock=None
    while reader.has_next():
        topic,data,_=reader.read_next()
        msg=deserialize_message(data,types[topic])
        if topic=="/clock":
            t=msg.clock.sec*10**9+msg.clock.nanosec
            if clock is not None and t<clock:
                raise RuntimeError("Simulated clock went backwards")
            clock=t
        elif clock is not None:
            if topic=="/aegis/visual_health":
                sample=json.loads(msg.data)
                stamp=sample["clock_ns"]
                if type(stamp) is not int or (source_clock is not None and stamp<source_clock):
                    raise RuntimeError("Invalid visual health source clock")
                source_clock=stamp
                if type(sample["dropout"]) is not bool or type(sample["accepted_updates"]) is not int:
                    raise RuntimeError("Invalid visual health payload")
                # Associate all three fields with the same receipt-clock sample.
                dropout.append((clock,sample["dropout"]))
                risk.append((clock,float(sample["risk"])))
                updates.append((clock,sample["accepted_updates"]))
            elif topic=="/aegis/visual_dropout":
                legacy_counts["dropout"]+=1
            elif topic=="/aegis/risk":
                legacy_counts["risk"]+=1
            elif topic=="/aegis/visual_updates":
                legacy_counts["updates"]+=1
            elif topic=="/cmd_vel":
                commands.append((clock,float(msg.linear.x),float(msg.angular.z)))
            elif topic=="/ground_truth/odom":
                p=msg.pose.pose.position
                t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                truth.append((t,float(p.x),float(p.y)))
    result=evaluate_dropout(dropout,risk,updates,commands,truth)
    result["evidence"]="native_mcap_atomic_visual_health_clock_associated_receipt_and_reference_pose"
    result["counts"]={"dropout":len(dropout),"risk":len(risk),"updates":len(updates),
                      "commands":len(commands),"ground_truth":len(truth)}
    result["legacy_topic_counts"]=legacy_counts
    if not all(legacy_counts.values()):
        result["passed"]=False
        result["reason"]="Missing independent diagnostic topic samples"
    (args.run/"dropout_report.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(json.dumps(result,indent=2,allow_nan=False),flush=True)
    return 0 if result["passed"] else 1


if __name__=="__main__":
    sys.exit(main())
