# AEGIS-VIO

Το AEGIS-VIO είναι ερευνητικό prototype για uncertainty-aware visual-inertial odometry και ασφαλή αυτόνομη πλοήγηση.

Κεντρικό ερώτημα: πώς μπορεί ένα σύστημα VIO να εκτιμά όχι μόνο την κίνηση του ρομπότ, αλλά και πότε η ίδια η εκτίμησή του έχει γίνει αναξιόπιστη ή μη ασφαλής;

## Κατάσταση

- **Implemented:** error-state EKF scaffold, covariance propagation, NEES/NIS, vision-quality score, adaptive measurement noise, risk-aware command policy, deterministic synthetic tests.
- **Prototype:** visual update placeholder, ROS2 scaffolding, dataset loaders where not fully validated.
- **Planned:** πλήρης MSCKF/factor-graph backend, EuRoC/TUM-VI/KITTI benchmark runs, risk calibration.

Δεν αναφέρονται benchmark αποτελέσματα χωρίς αναπαραγώγιμο configuration και αποθηκευμένα outputs.
