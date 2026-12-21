# Railway development guidance

Railway is a Python 3.11+ pygame-ce railway sandbox. The Demo baseline is frozen
after full manual-play verification on 2026-10-09; the current regression entry
point reports 36 passing scripts.

## Current authority

Read these first:

- `docs/architecture/current.md` — current architecture, risks, boundaries and target shape;
- `docs/maintenance_plan.md` — active maintenance and refactoring sequence;
- `docs/ui_ux.md` — current interaction and input rules;
- `docs/plan_layer_roadmap.md` — completed plan-layer implementation record;
- `docs/release/demo_release.md` — remaining release hygiene.

The progress snapshot, post-demo roadmap, architecture debt register, prototype
roadmap, and older research notes are historical references, not active task lists.
When historical material disagrees with the two current documents, the current
documents win. Do not append new status updates to the historical snapshot.

## Architecture rules

- Keep domain behavior in `model` or application services, never in rendering code.
- `model` must not depend on pygame, `view`, or concrete input events.
- `view` reads state or render snapshots; it does not own domain rules.
- Keyboard, mouse and GUI inputs become stable action IDs and then application commands.
- Keep plan intent, runtime plan execution, route, reservation and physical occupancy separate.
- Route/topology mutations go through the existing protection and reference-rewrite boundaries.
- Dynamic plan resolution is the current default. Fixed routes are compatibility or explicit advanced behavior.
- Debug and legacy paths must be named, documented and isolated before removal.

## Safe change sequence

1. Preserve the frozen Demo behavior and record the intended semantic change.
2. Add or update a focused regression/invariant scenario.
3. Run the relevant scripts, then `./tools/run_tests.sh`.
4. Perform a manual GUI check for changes involving trains, plans, signals, coupling, topology, persistence or input routing.
5. Update the current maintenance/architecture document or an ADR.

Avoid broad rewrites, unrelated formatting, speculative abstractions for 3D,
multiplayer or cargo, and new compatibility paths. The next structural goal is to
extract a window-independent `GameSession` and then move commands and services out
of `GameLoop`, as described in `docs/maintenance_plan.md`.

## Commands

```bash
uv sync
uv run python main.py
./tools/run_tests.sh
```

The test scripts use `SDL_VIDEODRIVER=dummy` and are intentionally executable
without a test framework. Keep that entry point working while the test layers are
gradually reorganized.

## Repository hygiene

Do not commit `manual_track.geojson`, caches, credentials, generated debug output,
or personal absolute paths. Use `apply_patch` for source/document edits when
possible. Keep compatibility behavior until its replacement and a focused test are
in place; then delete it deliberately and record the reason.
