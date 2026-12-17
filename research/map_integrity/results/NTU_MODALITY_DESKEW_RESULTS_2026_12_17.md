# Completed native LIVO/LIO and deskew experiments — 2026-12-17

Actual successful [deskew run 50035809743](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50035809743), revision 1341254f553f74f9d5f2f6af73ab3c137f5d778f, artifact 17109880814, report.json SHA256 2879680e06a3972360f495edc8603295b1223724c44fd1d45800a2110be4f77f. Actual successful [modality run 50039044105](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50039044105), revision 1b52ff06caf292fc7f3650d90abf0bc7df995e81, LIVO artifact 17110391971 (report SHA256 fca6ffa1e5ddbcaa2035a5e195ec2b7c1230aeab0617f83143e3aa9a183fbc7e), LIO artifact 17108513264 (report SHA256 a15a774c750240ac51bfa4b190632911ef8f704f385725c93c96dcbe0ab5e5ac). Original LIVO artifact 17107082365 retained. Downloaded all original artifacts and inspected their report JSON. Bag SHA256 matches across all four runs (1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8), Leica reference CSVs byte-identical. Reported support 2990/2990 samples over 150.754163027 s. These are native workflow results, not a new local sensor replay. 

| Configuration | Pose rows | Prism ATE RMSE m | Median m | Maximum m |
|---|---:|---:|---:|---:|
| Horizontal raw |1814|0.839782923|0.445145241|2.467152677|
| Horizontal deskew |1814|0.767678880|0.309970801|2.894851223|
| Vertical raw |1813|11.083996134|10.101553351|20.924518753|
| Vertical deskew |1813|18.249778442|18.129272681|29.705880400|
| Original FAST-LIVO2 LIVO |1810|0.032240438|0.023795131|0.094402687|
| Repeat LIVO |1810|0.032074511|0.023779370|0.091454194|
| LIO-only |1812|0.031997475|0.022826108|0.104638457|

Horizontal deskew reduces ATE by 8.59% but increases maximum error. Vertical deskew increases ATE by 64.65%. Do not claim general benefit. The native KISS-ICP previous-motion and point-time normalization model is not validated IMU deskew; no absolute timestamp correction. Raw paired baseline reproduces earlier single-modality ATE to numerical precision. LIO-only ATE differs from repeat LIVO by 0.077 mm (smaller than the difference of 0.166 mm between the two LIVO runs); maximum error is higher for LIO. This does not establish equivalence, statistical superiority, robustness to transient faults or absence of camera value. Different native scheduling and initialization; single examined development sequence. No held-out tuning. Preserve reserved sequences. 

The original #68 passed both CI and real experiment but conflicted with main in the results registry. Resolve by constructing a merge commit from current main with the four nonconflicting original files and append the new registry entries, retaining all other main content. Original experiment revision remains the immutable source of evidence. No estimator algorithm changes in this resolution. Fresh CI required.
