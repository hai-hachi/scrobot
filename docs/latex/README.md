# LaTeX mathematical notes

This folder contains editable LaTeX sources and their compiled PDFs for
repository-wide mathematical and estimation references.

## Build

From this directory, compile a document with:

```bash
latexmk -pdf -interaction=nonstopmode EKF.tex
```

Alternatively, run `pdflatex` twice when the document uses a table of contents
or cross-references. Commit the `.tex` source and matching `.pdf`; do not
commit intermediate `.aux`, `.log`, `.out`, or `.toc` files.

## Documents

- [Extended Kalman Filter (PDF)](EKF.pdf) — SCROBOT's 15-state EKF model,
  prediction and correction equations, current wheel/IMU measurement
  selections, covariance matrices, and tuning procedure.
- [Extended Kalman Filter (LaTeX source)](EKF.tex).
