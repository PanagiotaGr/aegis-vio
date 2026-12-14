# Verified V1_02_medium remaining-sequence replay

[Successful real dataset job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49257216541) | [Artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49257216541/artifacts/16735034817)

1571 common stereo pairs after the prespecified 100-pair skip, 75.40 m
ground-truth path, 1027 successful updates for each method (65.37%).
No fitted alignment; GT initial pose/velocity only. The JSON files here
are recovered from completed job logs.

| Metric | Fixed | Adaptive |
|---|---:|---:|
| ate_rmse_m_unaligned | 5.830292588228912 | 4.455523936630787 |
| translation_increment_rmse_m | 0.5326039893995343 | 0.3884438802615913 |
| ground_truth_path_length_m | 75.4004998426779 | 75.4004998426779 |
| ground_truth_pairs | 1571 | 1571 |
| camera_pairs | 1571 | 1571 |
| visual_updates | 1027 | 1027 |
| visual_update_fraction | 0.6537237428389561 | 0.6537237428389561 |
| mean_position_nees_3d | 2107.6299549236255 | 1320.9623701395033 |
| mean_nis_3d | 2.6875916057216043 | 1.7325176426147033 |

ATE reduction: 23.58%.
The earlier 600-pair subset had slightly worse adaptive ATE; the longer
development replay has lower adaptive ATE, but both absolute errors and
NEES are large. Neither result establishes held-out superiority or safety.

The absolute-error onset report has only 18 eligible positive samples
and zero negatives per method, so ROC-AUC is undefined. Risk detects one
of 18 samples for each method. This motivates a separately defined
future relative-drift task; do not treat it as the same label.
