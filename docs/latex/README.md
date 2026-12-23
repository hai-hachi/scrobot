# LaTeX mathematical notes

This folder is the repository location for editable LaTeX sources and their
compiled PDF outputs for mathematical and estimation references.

## Build

From this directory, compile a document with:

```bash
latexmk -pdf -interaction=nonstopmode EKF.tex
```

The command writes `EKF.pdf` beside its source. Alternatively, run
`pdflatex` twice when the document uses a table of contents or
cross-references. Keep the matching `.tex` and `.pdf` together; do not
commit intermediate `.aux`, `.log`, `.out`, or `.toc` files.

## Documents

- [Extended Kalman Filter (LaTeX source)](EKF.tex) — SCROBOT's 15-state EKF
  model, prediction and correction equations, current wheel/IMU measurement
  selections, covariance matrices, and tuning procedure.
