# Railway

A 3D-freeform, wagon-centric railway sandbox focused on flexible consists, clean multi-layer track graphs, and decoupled frontend/backend architecture.

> **Archived Python prototype**: The earlier Python/pygame prototype is preserved in the [`archive/python-prototype`](../../tree/archive/python-prototype) branch and tagged as `v0.1-python-freeze`.

## Structure

- `packages/core` (`@railway/core`) — Headless, DOM-free simulation core (track graphs, pathfinding, wagon/consist model, scheduling, snapshot protocol).
- `apps/web` (`@railway/web`) — Lightweight, replaceable Web frontend (2D wireframe + 3D-ready viewport consuming 3D snapshots).
- [`ARCHITECTURE.md`](./ARCHITECTURE.md) — Authoritative architecture contract and 1-month acceptance criteria.

## Commands

```bash
pnpm install
pnpm test        # Run core unit & scenario tests (Vitest)
pnpm typecheck   # Type-check all packages
pnpm build       # Build all packages
pnpm dev         # Start lightweight Web frontend
```
