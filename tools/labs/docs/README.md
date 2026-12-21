# Lab documentation

- [FRONTEND.md](FRONTEND.md): authoritative design rules for all future labs.
- [ARCHITECTURE.md](ARCHITECTURE.md): layout, ownership and compatibility requirements.
- [CONFIGURATION.md](CONFIGURATION.md): saved YAML and production publication boundaries.
- [smc_math.pdf](smc_math.pdf): controller mathematics.

To open every standalone lab dashboard in separate browser tabs, run `python3 tools/labs/open_all_standalone.py` from the workspace root after sourcing ROS 2 Jazzy and the workspace. It starts the dashboards in UI-review mode; labs that normally launch Gazebo at server startup use attach mode, so this does not start multiple simulations. Use `--dry-run` to preview the commands or `--no-browser` to print the local URLs.

During relocation, commands still use existing tools paths until the corresponding migration step is complete.
