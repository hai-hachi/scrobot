# Lab directory layout (R6)

Canonical HTTP transport is in backend/http_api.py; existing root HTTP paths are relative symlinks for source inspection and compatibility. Standalone dashboards live in web/index.html, except Odometry's current dashboard is web/dashboard.html to preserve its alternate legacy web/index.html. Root index.html paths are relative symlinks, not duplicate snapshots. The shared theme generator and Hub previews use canonical paths. Existing server entrypoints, API routes, result directories and production ROS packages remain unchanged.

Keep domain-specific modules in their current locations until their import and direct CLI contracts are audited. Legacy removal belongs to R7. Inline dashboard CSS and JS remain self-contained; splitting them is a separate frontend change, not required for directory relocation.
