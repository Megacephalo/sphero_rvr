## Context

The legacy node and the new `ros2_control` stack both open `/dev/ttyTHS1`; only one can run at a
time. The legacy checkout exists on both the development host and the dev kit, and the dev kit
has helper scripts in the home directory (e.g. `bashrc_aliases.sh`, `sphero_zed2i_record.sh`)
that may start it.

## Goals / Non-Goals

**Goals:** remove the package cleanly and leave no dangling references.

**Non-Goals:** porting legacy-only behaviour; deleting the upstream repository.

## Decisions

- **Remove rather than COLCON_IGNORE**: an ignored package still invites accidental use and
  rots; git history (upstream repository) preserves it if ever needed.
- **Sweep both machines**: references are searched on the host workspace and on the dev kit
  home directory, since helper scripts live outside the workspace.
- **Move, then delete**: the checkout is first moved out of `src/` and the stack is run for one
  session; deletion follows once nothing breaks.

## Risks / Trade-offs

- [A forgotten script still launches `rvrp_node`] → the reference sweep covers the dev kit home
  directory.
- [Need to compare against legacy behaviour later] → upstream repository remains available.
