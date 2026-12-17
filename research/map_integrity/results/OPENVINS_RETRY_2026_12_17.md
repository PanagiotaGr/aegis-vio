# Completed OpenVINS default-configuration retry — 2026-12-17

Both jobs passed in [run 50012971433](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50012971433). AEGIS revision 11d08664787a70da3a36c24a67fb99857e08d59b; upstream OpenVINS 69488123ed9362dd44b6f28e7f4680abbff1442b plus documented Jazzy header compatibility. Original comparison JSONs downloaded and inspected: V1_02 artifact 17099280638; MH_04 artifact 17097808525. No new estimator changes or synthetic evidence.

| Sequence | Common timestamp pairs | OpenVINS aligned ATE m | AEGIS fixed | AEGIS adaptive | AEGIS pixel fixed | AEGIS pixel adaptive |
|---|---:|---:|---:|---:|---:|---:|
| V1_02_medium | 1570 / 1571 | .04533175 | 4.57123471 | 3.66331202 | .24739845 | .26419337 |
| MH_04_difficult | 1875 / 1876 | 11723.44531889 | 3.74156095 | 3.74152158 | .59567390 | .61449265 |

OpenVINS pose rows 1591 and 1895 respectively. Maximum timestamp offsets .638485 ms and 3.586769 ms. OpenVINS translation increment RMSE .00194210 m and 27.69334760 m respectively. The default configuration's catastrophic divergence on MH_04 repeats the previously recovered run. This is a failed estimator trajectory, even though the workflow completes correctly; do not treat it as a representative nominal OpenVINS benchmark score or average it with V1_02. The ablation study [run 50014200616](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50014200616) is pending; root cause remains unresolved. Initialization differs between OpenVINS and AEGIS. No claim of external estimator superiority.
