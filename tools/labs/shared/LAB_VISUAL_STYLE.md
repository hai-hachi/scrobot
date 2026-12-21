# Frontend visual-style reference (compatibility path)

This file is retained because older notes and links refer to
`tools/labs/shared/LAB_VISUAL_STYLE.md`.

**The authoritative and only maintained frontend standard is
[`tools/labs/docs/FRONTEND.md`](../docs/FRONTEND.md).**

Do not add independent spacing, typography, shell, component, or responsive
rules here. The canonical page structure is one `.sc-shell` containing an
optional sibling `aside.sc-sidebar` and exactly one `main.sc-content`.
Do not create a nested generic `.content` wrapper or use `.content` as an
alias on the main element in new markup.

The Lab Hub follows the same shell contract. Its dynamic workspace belongs in
a named host inside `main.sc-content`; it is not a structural exception.

For the component inventory, Level A dimensions, FHD/QHD behavior, migration
rules, accessibility requirements, implementation ownership and test
commands, always update and consult `docs/FRONTEND.md`.
