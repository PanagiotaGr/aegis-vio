"""Prepare a single reference initialization and evaluate ROS replay offline."""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.audit_euroc import audit_sequence,read_stream
from scripts.run_euroc_stereo_inertial import gt_at
from aegis_vio.evaluation.metrics import ate_rmse,rpe_rmse


def prepare(sequence, conversion, output):
    bag = json.loads((conversion/"report.json").read_text())
    if not bag["roundtrip_verified"] or bag["sequence"] != sequence.name:
        raise ValueError("Invalid conversion provenance")
    root = sequence/"mav0"
    lt,_ = read_stream(root,"cam0",2)
    rt,_ = read_stream(root,"cam1",2)
    pairs = np.intersect1d(lt,rt,assume_unique=True)
    pairs = pairs[(pairs>=bag["start_ns"]) & (pairs<=bag["end_ns"])]
    if len(pairs) != bag["exact_stereo_pairs"] or len(pairs)<=101:
        raise ValueError("Unexpected stereo interval")
    t0 = int(pairs[100])
    gt,rows = read_stream(root,"state_groundtruth_estimate0",17)
    init = gt_at(t0,gt,np.array([r[1:] for r in rows],float))
    if init is None:
        raise ValueError("Missing initial reference pose")
    counts = bag["topic_counts"]
    config = {"initial_timestamp_ns":t0,"position":init[:3].tolist(),
              "quaternion_wxyz":init[3:7].tolist(),"velocity":init[7:10].tolist(),
              "expected_pairs":len(pairs)-100,
              "expected_counts":{"imu":counts["/imu/data"],"left":counts["/camera/left/image_raw"],
                                 "right":counts["/camera/right/image_raw"]}}
    output.write_text(json.dumps(config,indent=2)+"\n")


def evaluate(sequence, replay):
    report = json.loads((replay/"report.json").read_text())
    if not report["passed"]:
        raise ValueError("Incomplete native replay")
    gt,rows = read_stream(sequence/"mav0","state_groundtruth_estimate0",17)
    truth = np.array([r[1:] for r in rows],float)
    est, ref = [], []
    with (replay/"trajectory.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            v = gt_at(int(row["timestamp_ns"]),gt,truth)
            if v is not None:
                est.append([float(row["est_"+a]) for a in "xyz"])
                ref.append(v[:3])
    if len(est)<2 or len(est)<.95*report["processed_pairs"]:
        raise ValueError("Insufficient independent reference association")
    est,ref = np.array(est),np.array(ref)
    metrics = {"evidence":"real_euroc_native_dds_replay",
               "sequence":sequence.name,"associated_pairs":len(est),
               "ate_rmse_m_unaligned":ate_rmse(est,ref),
               "translation_increment_rmse_m":rpe_rmse(est,ref),
               "path_length_m":float(np.linalg.norm(np.diff(ref,axis=0),axis=1).sum()),
               "initialization":report["initialization"],
               "no_continuous_reference_correction":True}
    (replay/"metrics.json").write_text(json.dumps(metrics,indent=2,allow_nan=False)+"\n")
    print(json.dumps(metrics,indent=2,allow_nan=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest="command",required=True)
    prep=sub.add_parser("prepare")
    prep.add_argument("--sequence",type=Path,required=True)
    prep.add_argument("--conversion",type=Path,required=True)
    prep.add_argument("--output",type=Path,required=True)
    ev=sub.add_parser("evaluate")
    ev.add_argument("--sequence",type=Path,required=True)
    ev.add_argument("--replay",type=Path,required=True)
    a=p.parse_args()
    if a.command=="prepare":
        prepare(a.sequence,a.conversion,a.output)
    else:
        evaluate(a.sequence,a.replay)


if __name__=="__main__":
    main()
