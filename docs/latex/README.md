# LaTeX mathematical notes

This folder is the repository location for editable LaTeX sources and their
compiled PDF outputs for mathematical and estimation references.

## Build

From this directory, compile a document with:

```bash
latexmk -pdf -interaction=nonstopmode EKF.tex
latexmk -pdf -interaction=nonstopmode Madgwick.tex
```

Each command writes a matching PDF beside its source. Alternatively, run
`pdflatex` twice when the document uses a table of contents or
cross-references. Keep the matching `.tex` and `.pdf` together; do not
commit intermediate `.aux`, `.log`, `.out`, or `.toc` files.

## Documents

- [Extended Kalman Filter (LaTeX source)](EKF.tex) — SCROBOT's 15-state EKF
  model, prediction and correction equations, current wheel/IMU measurement
  selections, covariance matrices, and tuning procedure.
- [Madgwick orientation filter (LaTeX source)](Madgwick.tex) — quaternion
  kinematics, gravity-vector prediction, objective function, Jacobian and
  normalized gradient correction, IMU/MARG variants, ROS 2 implementation,
  and SCROBOT's active configuration.
