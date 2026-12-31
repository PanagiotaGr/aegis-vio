# AEGIS-VIO

Το AEGIS-VIO είναι ερευνητικό prototype για uncertainty-aware visual-inertial odometry και ασφαλή αυτόνομη πλοήγηση.

Κεντρικό ερώτημα: πώς μπορεί ένα σύστημα VIO να εκτιμά όχι μόνο την κίνηση του ρομπότ, αλλά και πότε η ίδια η εκτίμησή του έχει γίνει αναξιόπιστη ή μη ασφαλής;

## Πρόσφατη native προσομοίωση

<p align="center">
  <a href="assets/readme/native_gazebo_demo.mp4">
    <img src="assets/readme/native_gazebo_demo.gif" alt="Πρόσφατη native Gazebo προσομοίωση του AEGIS-VIO" width="100%" />
  </a>
</p>

[▶️ Άνοιγμα του πλήρους video MP4](assets/readme/native_gazebo_demo.mp4) ·
[Machine-readable report](assets/readme/native_gazebo_demo.json)

Η τελευταία καταγεγραμμένη εκτέλεση έγινε σε native Gazebo με stereo cameras, IMU, ROS 2 telemetry και command guard. Καταγράφηκαν 131 stereo pairs, 1.310 IMU messages, 46 visual updates και πλήρης διάρκεια 13 s. Πρόκειται για evidence ολοκλήρωσης του simulation pipeline και όχι για validation σε φυσικό ρομπότ.

## Κατάσταση

- **Implemented:** error-state EKF/ESKF, stereo visual front-end, covariance propagation, NEES/NIS, adaptive measurement uncertainty, structureless stereo update, risk-aware command policy και LiDAR/health guards.
- **Validated workflows:** deterministic synthetic experiments, EuRoC stereo–inertial replays, covariance/drift diagnostics, native Gazebo/ROS2 missions και real-data EuRoC/KITTI/map-integrity workflows.
- **Prototype / limitations:** το visual update και το structureless backend παραμένουν ερευνητικά prototypes· η uncertainty calibration είναι ανεπαρκής σε δύσκολες ακολουθίες και δεν υπάρχει physical-robot safety certification.
- **Planned:** πλήρης MSCKF/factor-graph backend, ανεξάρτητη cross-environment calibration, matched disturbance studies και φυσικές δοκιμές μόνο μετά από ανεξάρτητη validation.

Τα αποτελέσματα διατηρούνται με configuration, provenance και αποθηκευμένα outputs. Δεν πρέπει να ερμηνεύονται ως επίσημα benchmark ή ως πιστοποίηση ασφάλειας.

Για εγκατάσταση και εκτέλεση, δείτε τις [οδηγίες εγκατάστασης](docs/INSTALLATION_EL.md) και την [κύρια τεκμηρίωση](README.md).
