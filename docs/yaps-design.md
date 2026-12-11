# YAPS — Yet Another Particle Solver

Design notes, v0.1 (2026-11-21)

## Goal

A particle solver for Houdini that artists use like ordinary SOPs. Heavy lifting is done in C++ verbs, user logic is written in VEX/VOPs, and frames are cached in memory through a Solver SOP. No DOP network to manage.

## Architecture

YAPS ships as an HDA wrapping a **Solver SOP**. Each substep runs one compile block:

```
Prev_Frame
  │
┌─ Compile Block ───────────────────────────────────────────┐
│ yaps_prestep   (C++ verb) neighbours, built-in forces,    │
│                sources, writes detail yaps_dt             │
│      │                                                    │
│ user_forces    (editable subnet) wrangles / VOPs /        │
│                any compiled SOP, ported POP HDAs          │
│      │                                                    │
│ yaps_advect    (C++ verb) integrate, drag, SDF collide,   │
│                reset accumulators                         │
└───────────────────────────────────────────────────────────┘
  │
output
```

- `user_forces` is listed under the HDA's **Editable Nodes**, so users can edit it inside the locked asset.
- The C++ stages are `SOP_NodeVerb`s with `COOK_INPLACE`, so geometry passes through the block without copies. Expect exactly **one** copy-on-write per step: the Solver SOP cache holds the previous frame.
- Substeps come from the Solver SOP; the whole chain runs per substep.
- Colliders enter through a Solver SOP input as level-set VDBs built outside the solver. Inputs are not interpolated per substep: for animated colliders, blend previous and current SDFs or use a collider velocity grid (TODO).
- Persistent solver state lives in the geometry (detail attributes, extra prims). Expensive rebuild-on-change data, such as collider SDFs and acceleration grids, may live in a verb's `SOP_NodeCache`, keyed on input data ids. It must be safe to lose that cache.
- Cache memory: expose the Solver SOP memory limit on the HDA, and offer a file-cache toggle for large runs.

## Attribute conventions (POP-compatible)

Follow POP solver conventions so ported POP VEX works unchanged:

| Attribute | Type | Meaning |
|---|---|---|
| `P`, `v` | vector | position, velocity |
| `force` | vector | accumulator; integrated and **reset to 0** by `yaps_advect` each substep |
| `mass` | float | default 1 |
| `pscale` | float | collision radius (falls back to the node parm) |
| `targetv`, `airresist` | vector, float | drag towards a target velocity (POP Drag / POP Wind convention) |
| `stopped` | int | skip integration |
| `id`, `age`, `life`, `dead` | — | lifecycle (handled in prestep, TODO) |
| detail `yaps_dt` | float | substep size; use it instead of `@TimeInc` in user VEX |

## Porting POP nodes

Many POP DOPs are VEX snippets: POP Force, Drag, Wind, Axis Force, Attract, Speed Limit, Curve Force, and others. Port each one as a small SOP HDA (attribute wrangle plus parms) that can be dropped into `user_forces`. Rules:

- Replace DOP globals (`@TimeInc`, `@SimTime`, object/field references) with `yaps_dt` and SOP inputs.
- Write to `force`, `targetv` and `airresist` the same way POPs do. Don't integrate inside the wrangle.
- Fields such as wind volumes or velocity fields come in as extra inputs to the wrangle instead of DOP field data.

## Engineering rules

- Verbs keep no state; all simulation state lives in the geometry.
- Randomness is hashed per particle (`id`, frame, substep, salt), never a shared seed.
- No writes to shared structures (groups, counters, seeds) inside parallel loops; mark points with attributes and apply topology changes serially.
- Regression scenes and a unit-test HDA from day one.

See `yaps-v0-review.md` for what we're carrying over from the original YAPS v0.2: collision behaviours, hit attributes, analytic ground/domain colliders, accurate collider sampling, and emitter features.

## Roadmap

1. **Core**: `yaps_advect` (symplectic Euler, drag, SDF collision), `yaps_prestep` (dt, age/life/dead, simple sourcing), HDA wrapper.
2. **POP library**: port the common POP forces as SOP HDAs, plus a sourcing HDA.
3. **Collisions**: moving colliders (velocity/interpolated SDF), continuous collision for fast particles, particle–particle collision via neighbour grid, stick/slide/kill responses.
4. **Advanced solvers**: PBD (constraint iterations in a verb, neighbours from `PointIndexGrid`), SPH (density/pressure passes on neighbours), FLIP (particle↔grid transfer and pressure projection: the largest piece; evaluate reusing Houdini's pressure solve vs. our own).

## Open questions

- Target particle counts and main use cases (debris, sparks, fluids, grains).
- Whether neighbour grids should persist between substeps (cache keyed on topology).
- Sourcing inside the solver vs. merging new points before `yaps_prestep`.
