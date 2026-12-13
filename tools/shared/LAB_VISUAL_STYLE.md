# SCROBOT lab visual styles

The seven standalone non-Nav2 lab dashboards deliberately retain their existing layout and JavaScript handlers while sharing one compact visual overlay.

- Source of truth: `tools/shared/lab_theme.css`
- Embedded in: Lighting, Camera/AprilTags, Mobility, Odometry, YOLO and Mesh HTML `<style>` blocks, plus `performance_lab/web/style.css`.
- Keep the overlay last in each stylesheet so local components work but basic color, heading, field, button, table and responsive styling remain consistent.
- Palette: navy background, blue-grey borders and cards, cyan for controls/selection, green for success, amber for warning, red for failures. No ornamental gradients in the overlay.
- Existing plots preserve their application-level signal colors. Do not globally recolor plotted lines or change SVG/canvas drawing code.
- There is no runtime CSS fetch: individual lab servers remain self-contained.

To update a design token once, edit `tools/shared/lab_theme.css`, then run:

```bash
python3 tools/shared/sync_lab_theme.py --write
python3 tools/shared/sync_lab_theme.py --check
python3 -m unittest tools.test_lab_visual_style -v
```

This is a style-only change. Validate visually in an actual browser at multiple widths, especially for camera feeds, controls, tables and charts.
