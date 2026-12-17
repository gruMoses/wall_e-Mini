# Review instructions

WALL-E is a real robot. Failure in this repo means the robot drives into a person, an animal or the garage door, or fails to stop when it should. Anything that can cause that is always Important.

- A claim about behavior needs a file and a line as evidence.
- If a bug is part of a pattern, say so, so every case gets fixed.
- When motion, follow-me, waypoint nav or a stop path changes, check the "Do not" rules and the person stop hold in `CLAUDE.md`, and say which ones the change touches.
- When a value that `pi_app/tests/test_config_invariants.py` pins changes, the PR needs Kevin's word in its description.
- A change that touches FOLLOW_ME or WAYPOINT_NAV must keep every protection; only MANUAL may be relaxed (CLAUDE.md, "Safety principle").
- Skip lockfiles, generated code, `docs/` history and anything CI already checks.
- Style and naming are a Nit. Report five of those at most.
