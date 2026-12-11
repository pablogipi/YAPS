# YAPS - Yet Another Particle Solver

Houdini HDK particle solver: compiled SOP verbs run inside a Solver SOP, with an
editable VEX/VOP network for artists. Design notes: `docs/yaps-design.md`.

## Layout

| Path | Contents |
|---|---|
| `package.py` | rez package, one variant per Houdini build (21.0.792, 22.0.466) |
| `cmake/YapsHoudini.cmake` | finds Houdini, C++20 for H22 / C++17 for H21, `yaps_add_plugin()` |
| `src/` | new YAPS verbs (`yaps_advect`, later `yaps_prestep`, `yaps_source`) -> `yaps_sops` |
| `legacy/` | the original v0.2 `SOP_YAPS` (2014-2020), with its unit-test HDA, help, example scenes (`hip/`) and geometry (`geo/`). Built to run the old scenes; `-DYAPS_BUILD_LEGACY=OFF` to skip |
| `docs/` | design notes and the v0.2 review |

## Build

Rez (the studio way, like `houdini_plugins`):

```bash
rez build --install
rez env yaps houdini-21.0.792 -- houdini     # or houdini-22.0.466
```

Without rez, in a shell where `$HFS` is set:

```bash
cmake -S . -B build && cmake --build build
cmake --install build --prefix <dir>        # then add <dir>/houdini to HOUDINI_PATH
```
