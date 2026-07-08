# AEGIS-VIO Website Scaffold

Status: **Planned**

The website should be a clean research project page, but it must not imply benchmark results that are not committed in the repository.

## Target stack

- Next.js
- TypeScript
- TailwindCSS
- Framer Motion

## Required sections

1. Hero: uncertainty-aware visual-inertial odometry for safe autonomy.
2. Research question: when does the estimator become unsafe or unreliable?
3. System architecture diagram.
4. VIO pipeline diagram.
5. Uncertainty and risk visualization.
6. Code-generated demo GIF from `assets/demo.gif`.
7. Experiment registry with Implemented / Prototype / Planned / Pending status.
8. Dataset policy and reproducibility checklist.
9. Roadmap and citation.

## Honesty rules

- Use `Pending` for EuRoC/TUM-VI/KITTI results until artifacts exist.
- Label the visual update as Prototype until a full reprojection or MSCKF/factor-graph backend is implemented.
- Do not use phrases such as state-of-the-art unless supported by reproducible comparisons.
