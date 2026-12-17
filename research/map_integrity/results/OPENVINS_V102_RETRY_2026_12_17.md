# Successful OpenVINS V1_02 retry — 2026-12-17

[Completed job 154166950444](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50012971433/job/154166950444), [original artifact 17099280638](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50012971433/artifacts/17099280638). Source AEGIS revision 11d08664787a70da3a36c24a67fb99857e08d59b. Downloaded the completed automated comparison JSONs. Both the Git provenance capture and comparison succeeded. Upstream OpenVINS pinned revision and Jazzy header patch unchanged; independent initialization vs AEGIS reference initialization.

| Method | Common-timestamp SE(3)-aligned ATE RMSE m | Translation increment RMSE m |
|---|---:|---:|
| OpenVINS | .04533175 | .00194210 |
| AEGIS fixed | 4.57123471 | .46840816 |
| AEGIS adaptive | 3.66331202 | .37038041 |
| AEGIS structureless fixed | .24739845 | .00749644 |
| AEGIS structureless adaptive | .26419337 | .00761250 |

1570/1571 AEGIS reference rows associated, 1591 OpenVINS pose rows, maximum association offset 0.638485 ms. OpenVINS achieves about 4.5 cm ATE; the earlier recovered run gave 5.1 cm. This is repeat evidence for one recording, not an external benchmark across all EuRoC. OpenVINS outperforms all AEGIS methods here. MH_04 comparison and configuration ablations are pending at time of writing. No claims of AEGIS general superiority.
