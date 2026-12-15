# Review: YAPS v0.2 (2014–2020) as input for the new YAPS

Source: the original SOP_YAPS (H15–H18, ~12k lines: `SOP_YAPS.cpp/.h`, `YAPS_Field.cpp/.h`, `YAPS_Types.h`, `YAPS_Util`).

## What v0.2 is

A single stateful SOP that runs the whole simulation inside `cookMySop`. It advances from the last cooked time to the current frame, with substeps, emitters, colliders and fields given as multiparms. Each substep does: update inputs (cooking them at start, end and mid substep time) → emit → process particles in parallel (fields → age/death → forces/drag → advect → collisions) → delete dead points.

## Worth carrying over

| v0.2 feature | Where it goes in the new YAPS |
|---|---|
| **Collision behaviours** (`PASSTHROUGH, KILL, BOUNCE, STICK, SPLIT`) + bounciness/friction/roughness/offset/threshold per collider | `yaps_advect` collision response, a per-collider setting. Split → a separate stage that creates points. |
| **Collision output attributes** (`colN`, `colP`, `colUVW`, `hascollided`, `collided` that persists across substeps) | Rename to POP's hit attributes (`hitnml`, `hitpos`, `hituv`, `hitnum`, `hittime`, `hitid`) so POP-style VEX works. |
| **Analytic colliders** (ground plane, oriented domain box, heightfield terrain) | Keep them as analytic paths in `yaps_advect`: much cheaper and more exact than turning them into SDFs. |
| **Collider geometry auto-detection** (SDF / fog / metaball / poly / point cloud) | Collider inputs accept several types, with a fast SDF path; polygons use `GU_RayIntersect` for "accurate" mode. |
| **"Accurate" colliders and emitters**: geometry sampled at the start, middle and end of each substep, with in-between interpolation for moving polygons | The answer to "Solver SOP inputs aren't interpolated per substep": give the HDA *previous/current* collider inputs and interpolate inside the verb. |
| **Field types**: force, advect, drag, kill, density, target, split into motion vs state fields | Become field-driven SOP HDAs for `user_forces` (VEX + `volumesample`), or a C++ `yaps_fields` stage if VEX is too slow. |
| **Emitters**: sequential, random or all points; emit attribute as an int switch or a probability; inherited velocity and variance; attribute and group inheritance via `GA_AttributeRefMap`; `justBorn` and per-emitter groups; max particles | A `yaps_source` verb, or a source HDA, run before `yaps_prestep`. |
| **Attribute × parameter multipliers** (mass, drag, bounciness, friction) | Keep: the parameter is the default, and the point attribute scales it. |
| **State bitmask** (MOVING, BIRTH, DEATH, STUCK, COLLIDED, …) | Keep it internal; show artists plain attributes (`stopped`, `dead`, …) for VEX. |
| Preview colour, guides, profiling, outliner, **unit-test HDA** | The preview colour and guides become HDA visualisers. Keep the unit-test HDA and example scenes from the start. |

## Problems not to repeat

1. **The cache is written but never read.** `Cache::appendFrame` copies every frame and is never cleared within a run, and `max_frames`/`max_mem` are never enforced. `getCurFrame()` has a typo (`offset = frame = m_first_frame`), and `m_first_frame` is never initialised. Scrubbing backwards shows the last simulated state, and memory grows without limit. → The Solver SOP cache replaces this.
2. **Data races in the threaded loop.**
   - `m_pDeadParticles_grp->addOffset()` is called from every thread with no lock; writes to a group aren't thread-safe.
   - `Field::m_seed` / `SYSfastRandom(m_seed)` is shared state changed by every thread (collision threshold, density, roughness). It's a race, and results depend on thread scheduling.
   → New rule: per-particle hashed randomness (`id`, frame, substep, salt) and no writes to shared state in parallel loops. Mark deaths in an attribute and delete serially afterwards.
3. **Bug in goal velocity and drag.** `vel -= m_goalvel_prm` subtracts a *scalar* from every component. With drag in between, velocity decays towards `(g, g, g)` instead of a goal vector, so particles with drag drift diagonally (default 0.1). The help text also says goal velocity is a bounce/friction cutoff, which isn't what the code does. → In the new code, drag targets `targetv` (a vector), and resting velocity is a separate cutoff in collisions.
4. **A stateful node.** `m_lastCookTime`, the emitter `sourceptnum` and the seeds live on the node, so results depend on cook history. That breaks compiled blocks, PDG farming and parallel contexts. → All state lives in the geometry (detail attributes); verbs have no state.
5. **Cooking inputs at other times from inside the cook** (`OP_Context` start/end/aux). It works in a classic SOP but doesn't fit compiled verbs. → Bring the time samples in as inputs (Time Shift in the HDA).
6. **Monolithic UI and code**: ~200 hand-built `PRM_Template`s and multiparms in one 5k-line file, plus the old `THREADED_METHOD` API. → DS/proto parameters per verb, `UTparallelFor`, small stages.
7. **The CVEX tab was planned but never built.** The new design's editable `user_forces` network is what that tab was meant to do.

## Effect on the design

- `yaps_advect` gains: collision behaviours, POP hit attributes, analytic ground/domain colliders, and two-sample (prev/current) collider interpolation.
- New stage: `yaps_source` (the v0.2 emitter features).
- New rule in the design doc: per-particle hashed randomness and no writes to shared state in parallel loops.
- Bring the unit-test HDA and example scenes back as the regression suite from the start.

## Lessons from bringing v0.2 back on Houdini 21 (Dec 2026)

Bugs found running the old scenes, and what they mean for the new solver.

| What happened | Lesson for the new YAPS |
|---|---|
| `Cache()` declared but never defined: the DSO loaded (lazy binding) and Houdini exited with `undefined symbol` on node creation | Check `nm -Cu` on plug-ins after building; on Windows MSVC refuses to link this. Opt-in `-DYAPS_NO_UNDEFINED=ON` exists (ignore tbb/openvdb symbols) |
| Handles bound once to the output detail; Houdini can hand a SOP a new, **empty** output detail on any cook (e.g. a displayed Blast downstream holds the old one) | Never keep simulation state in `gdp` between cooks. v0.2 now simulates in a node-owned detail and copies it out; the new design keeps state in the Solver SOP |
| Guides cooked before the first cook read uninitialised parameter caches; handles read when the attribute is off (substeps crash) | Initialise every member; check handles with `isValid()` before use; guides must not depend on cook state |
| `GU_Detail::duplicate()` drops **private** attributes (`emitterindex`) | Avoid private attributes for state that must survive copies, or carry it separately |
| Field destructor `unlock()`ed handles that were never locked; collider/field arrays misaligned with their multiparm index | Use RAII for handles; keep arrays indexed exactly like their parameters, with disabled placeholders |
| Animated parameters (`$FF == 1`, animated domain) were treated as edits and reset the sim every frame | Distinguish edits from time: ignore time-dependent parameters in reset checks |
| Narrow-band VDB colliders leaked: past the band the gradient is zero and the distance clamped | For SDF collisions, find the surface crossing along the step (start outside to end inside) and take the normal there, rather than projecting from the end position |
| `isParmDirty()`, `propagateModification()` and `opChanged()` don't tell a SOP that something **upstream** was edited (only `OP_UI_CHANGED` arrived) | Use a `DEP_MicroNode` with each source's `dataMicroNode()` as input; its `becameDirty()` fires on edits anywhere upstream and not on time changes. This is how the v0.2 cache invalidates, and how DOPs do it |
| The cache needs state that isn't in the geometry: next id, seeds, emitter source point | Keep *all* simulation state in the geometry (detail attributes) so any frame is a complete restart point |
| The Seed parameter never did anything (`m_seed` uninitialised) | Hashed per-particle randomness (`id`, frame, substep, salt), as already in the design rules |
