"""Frozen EuRoC predictor transfer to independent real TUM-VI recordings."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from research.map_integrity import real_health_study as health
from research.map_integrity.selective_integrity import disjoint_indices, matched_curve
from research.map_integrity.tum_vi_replay import ROOMS

SOURCE_REVISION="106c5f8b21f3e0081ca7494a18067980f296b7e3"
EXPECTED={
 "pixel_fixed":{"V1_01_easy":"29ae67e7210d215f96404aa344c6a312242c7e6f521340864af375027a782c8e",
                "V1_02_medium":"edb6a8768eaf0162564d6086cdd425621be58ab37649d5a84394e2a5630c04fc"},
 "pixel_adaptive":{"V1_01_easy":"9a687b7b20e945bf835f1f641f85f56cbb9901c6015ab984433123812558aafc",
                   "V1_02_medium":"1dcfd6b0d9dd99a89068c6c307daab0f02b31cbaba3ada3dfe4aa8ef85c9a84e"}}


def study(source,target):
    for seq in health.CAL:
        m=json.loads((source/seq/"manifest.json").read_text())
        if m["revision"]!=SOURCE_REVISION or m["evidence"]!="real_euroc_stereo_imu_development_replay":
            raise ValueError("Unexpected source provenance")
    manifests={s:json.loads((target/s/"manifest.json").read_text()) for s in ROOMS}
    if any(m["evidence"]!="real_tum_vi_room_stereo_imu_development_replay" or m["room"]!=s
           or not m["acquisition"]["archive_sha256"] for s,m in manifests.items()):
        raise ValueError("Unexpected target provenance")
    if len({m["revision"] for m in manifests.values()})!=1:
        raise ValueError("Mixed target revisions")
    report={"scope":"frozen_cross_dataset_EuRoC_to_real_TUM_VI_development_transfer",
            "source_revision":SOURCE_REVISION,"target_manifests":manifests,"methods":{}}
    for backend in health.METHODS:
        cal={}
        for seq in health.CAL:
            p=source/seq/f"{backend}.csv"
            if hashlib.sha256(p.read_bytes()).hexdigest()!=EXPECTED[backend][seq]:
                raise ValueError("Source CSV differs from original frozen fit")
            cal[seq]=health.load(p)
        model=health.fit(list(cal.values()))
        cs={s:health.scores(v,model) for s,v in cal.items()}
        thresholds={k:health.weighted_quantile([cs[s][k] for s in health.CAL],.8) for k in cs[health.CAL[0]]}
        result={}
        for seq in ROOMS:
            path=target/seq/f"{backend}.csv"
            x,y,t=health.load(path)
            pred=health.scores((x,y,t),model)
            idx=disjoint_indices(t)
            result[seq]={"csv_sha256":hashlib.sha256(path.read_bytes()).hexdigest(),
                         "matched":{k:matched_curve(v,y) for k,v in pred.items()},
                         "nonoverlap":{k:matched_curve(v[idx],y[idx]) for k,v in pred.items()},
                         "source_threshold":{k:health.evaluate(v,y,thresholds[k]) for k,v in pred.items()}}
        report["methods"][backend]={"thresholds":thresholds,"recordings":result,
                                     "model":{"mean":model[0].tolist(),"std":model[1].tolist(),"beta":model[2].tolist()}}
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source",type=Path,required=True)
    p.add_argument("--target",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(study(a.source,a.target),indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    main()
