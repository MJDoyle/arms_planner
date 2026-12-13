# Development notes: grasp editing, jig methods and terrain jigs (December 2026)

A record of a few days of work with Claude Code on the `jig-methods` branch:
what was asked for, what was built, the problems found along the way, the
results, and open ideas. The design of the new jig generators is documented
in full in [jig_methods.md](jig_methods.md); this file is the history and
context around it.

---

## 1. Summary of requests, in order

| # | Request | Outcome |
|---|---------|---------|
| 1 | Dragging a grasp gizmo in edit mode makes it jump slightly in z; also allow showing one grasp at a time (at pick and place) | Fixed the jump; added "Show selected grasp only" |
| 2 | Why is the GitHub push rejected? | Remote was ahead; rebase then push |
| 3 | Size of the 70 `assembler_working` STLs | Reported |
| 4 | Run the fix and push, "Include those files for now" | Rebased and pushed with the STLs |
| 5 | Toggle for simplified grasps in light green (cylinder for vacuum, plates for parallel gripper) | Added "Simplified grasp geometry" checkbox |
| 6 | Jig development environment: dropdown of jig methods, "just generate jigs", toggle visibility of parts in jigs | Added Jigs folder in the viewer and planner flags |
| 7 | Reminder of how to run the planner | Answered |
| 8 | Do the overlap numbers depend on pocket clearance? | Yes; explained, evaluation reworked to report overlap independent of clearance |
| 9 | Big task: research and design several new jig generation methods from scratch | Five terrain-based methods implemented and evaluated on 76 parts |
| 10 | Slots are a push fit: make the jig 0.3 mm larger | Footprint is now bay + 0.3 mm |
| 11 | Base only needs to span the holder; can have holes | Base is now a rim plus a lattice of low bars |
| 12 | Where are the jig STLs saved? | Answered (see §4.6) |
| 13 | New method like the rib nest but with a sparse fence, with a sparsity setting | Added `rib-nest-sparse` and the "Fence coverage" slider |
| 14 | Commit and push as a new branch | Committed `855cb0e` on `jig-methods` and pushed |
| 15 | Is there a physics sim checking part stability? Could it extend to assembly steps and auto-generate supports? | Assessment only, no code (see §7) |

---

## 2. Viewer: grasp editing

File: `python/arms_planner_gui/arms_planner_gui/viewer.py`

### 2.1 The z-jump when dragging a grasp

**Cause.** When a grasp was dragged, `sync_edit_positions` set every tool
handle to the grasp anchor position, overwriting each handle's own offset from
the anchor. The tool geometry is not centred on the anchor, so the first drag
event snapped it by that offset, which showed up mostly in z.

**Fix.** `rebuild_edit_scene` now records, per handle, the offset from the
grasp anchor (`"deltas"`). `sync_edit_positions` sets
`h.position = anchor + delta`, so the relative geometry is preserved.

### 2.2 Showing one grasp at a time

- New state `edit_focus` and function `apply_edit_visibility()`.
- A "Show selected grasp only" checkbox hides every grasp except the one being
  edited, at both the pick and the place pose.
- The focus resets whenever the edit panel is rebuilt.

### 2.3 Simplified grasp geometry

- A "Simplified grasp geometry" checkbox in the Grasps folder.
- When on, the vacuum tool is drawn as a cylinder (`_simple_nozzle()`,
  `_cylinder_mesh()`) and the parallel gripper as a pair of plates, all in
  light green (`_SIMPLE_GRASP_COLOUR = (144, 238, 144)`).
- `load_grasps`, `load_jaws` and `_tool_preview` honour the flag;
  `reload_grasps()` redraws when it changes.

---

## 3. Git housekeeping

- **Push rejected:** the remote branch had commits the local one lacked.
  Resolved with `git pull --rebase` and then `git push`.
- **assembler_working STLs:** the 70 generated STL files were included in the
  push at the user's request ("Include those files for now"). They may be
  worth moving out of the repo or into Git LFS later.
- **Branch:** all the jig work is on `jig-methods`, commit `855cb0e`, pushed to
  `origin/jig-methods`. The commit title says "four terrain-based jig
  generators", but there are five (the sparse-fence variant was added after
  the title was written). It was left unchanged to avoid a force-push.

---

## 4. Jig development environment

### 4.1 Planner (`arms-plan`) flags

Added in `src/main.cpp`:

| Flag | Meaning |
|------|---------|
| `--jig-method <key>` | Which generator to use (validated against the registry) |
| `--list-jig-methods` | Print `key<TAB>label<TAB>description` for each method and exit |
| `--fence-coverage <0..1>` | Share of the fence kept, for `rib-nest-sparse` (default 0.5) |

When generating jigs the planner deletes stale `jig_*.stl` files in the output
directory first, and records the method in the manifest (`"jig_method"`).

### 4.2 Method registry

`include/assembler/JigMethods.hpp`, `src/JigMethods.cpp`.

- `JigRequest` carries everything a generator needs: name, shape, clearance,
  bay size and index, output directory, finger slots (parallel-gripper
  keep-outs), the press point (where a vacuum nozzle pushes down, if known) and
  the fence coverage.
- `JigMethod` has a key, label, description, whether it supports finger
  slots, and a `build(JigRequest)` function that writes the STL and returns
  the world z of the part centroid.
- Registered methods, in order: `cradle` (default), `nest`, `rib-nest`,
  `kinematic`, `tripod-fence`, `rib-nest-sparse`, `ring-wall`, `four-walls`,
  `four-pegs`, `pins`, `sampled-pins`.
- Height conventions were normalised across the old methods so that every
  method returns the same thing.

`Assembler::generateNegatives` now builds a `JigRequest` and calls
`method->build(req)`. The press point is the part centroid plus the grasp
offset, when the part has a grasp. Parallel-gripper parts get finger slots;
a warning is printed if the chosen method does not support them.

The older cradle generators (`AdvancedCradleGenerator`,
`SparseCradleGenerator`, `TestCradleGenerator`) now take the output
directory as an argument instead of writing to a fixed `OUTPUT_DIR`.

### 4.3 Viewer: Jigs folder

- Dropdown of methods, populated by running `arms-plan --list-jig-methods`
  (falls back to a built-in list if that fails), with the description shown
  below it.
- **Generate jigs only** button: runs the planner with `--no-path --no-grasps`
  and writes to `arms_output/<stem>/jigs_only/`.
- **Show jigs** and **Show parts in jigs** checkboxes.
- **Pocket clearance (mm)** number input.
- **Fence coverage** slider (0.1–1.0, default 0.5), enabled only for methods
  whose key contains "sparse".
- Scenes without an assembly sequence are handled: every part is treated as
  unassembled and the stage panel says so.
- `_plan_common_args()` builds the shared planner arguments for both "Plan"
  and "Apply edits" regeneration.

`scene_document.py` gained a `jig_method` field read from the manifest.

### 4.4 Tessellator centroid fix

`src/Tessellator.cpp` computed the part centroid *before* meshing. OpenCASCADE
bounding boxes use the triangulation when one exists and the looser exact
geometry otherwise, so on curved parts the centroid was off by up to 0.5 mm.
This showed up as a 0.5 mm overlap between the PipeBot wheel and its jig. The
centroid is now taken after `mesher.Perform()`, which also corrects the GLB
and collision meshes.

### 4.5 How to run

```bash
# list methods
./build/arms-plan --list-jig-methods

# jigs only, chosen method
./build/arms-plan <design>.arms --jig-method rib-nest-sparse --fence-coverage 0.4 \
    --no-path --no-grasps
```

Or use the viewer's Jigs folder and press **Generate jigs only**.

### 4.6 Where jig STLs are saved

In the planner's output directory, named
`jig_<part name>_size_<bay size>_index_<bay index>.stl`. From the viewer this
is `arms_output/<design stem>/` for a full plan, or
`arms_output/<design stem>/jigs_only/` for "Generate jigs only".

---

## 5. The new jig methods (terrain jigs)

Full design notes: [jig_methods.md](jig_methods.md). Code:
`include/assembler/TerrainJig.hpp`, `src/TerrainJig.cpp`.

### 5.1 Requirements given

- Fit slots 5 mm deep, 40×40 or 60×60 mm (now +0.3 mm for a push fit).
- Sparse, because the jigs are printed.
- The part lifts straight out from above, but is constrained in the other
  translations and rotations.

### 5.2 Key idea

A jig that releases its part straight up, and prints from its base with no
overhangs, is exactly a **height field**: at each (x, y) it is solid from the
slot floor to some height H(x, y). This is the lower half of a two-part mould
(a "terrain" in castability terms). So every method is a rule for choosing H
on a grid over the slot:

- The part's lower envelope, eroded by the clearance (a min-filter), is a
  ceiling U that H must never exceed. This guarantees removal.
- Where H reaches U under the part, it **supports** the part.
- Where H rises beside the part's outline, it **locates** the part.

### 5.3 Shared machinery

- Exact lower-envelope rasterisation (each triangle clipped against each grid
  cell), 0.2 mm grid, heights rounded down to 0.1 mm.
- Euclidean distance transforms to the part's shadow and to the footprint edge.
- **Open-frame base:** a 2 mm rim at full slot depth (the push fit) plus a
  lattice of 1.6 mm × 2 mm bars on a 10 mm pitch, instead of a solid plate.
- **Locating height:** about 35 % of the part height, clamped to 2–6 mm, with
  a 1 mm 45° lead-in chamfer.
- **Stability-based support reach:** support is extended upward only until
  the supported region surrounds the centre of mass with a margin, which
  avoids tall towers under high overhangs.
- **Connectivity pass:** islands are tied back to the rim with bars so each
  jig prints as one piece.
- Corner orientation notch, watertight binary STL output.

### 5.4 The five methods

| Key | Support | Location | Notes |
|-----|---------|----------|-------|
| `nest` | Raised everywhere under the part (within reach) | Solid wall band round the part | Most material, most robust |
| `rib-nest` | Conformal ribs on a 6 mm pitch | Thin 1.6 mm fence | Good general default |
| `kinematic` | Three pads chosen for stability (COM and press point inside the triangle) | Four posts chosen for planar form closure | Sparsest; falls back to a fence when no post set holds |
| `tripod-fence` | Three pads | Thin fence | Between kinematic and rib-nest |
| `rib-nest-sparse` | Conformal ribs | Fence broken into segments; "Fence coverage" sets the share kept | Segments spaced by distance along the outline |

**Kinematic posts.** Candidate posts lie on a ring just outside the clearance.
Sets of four are scored with a Ferrari–Canny-style form-closure metric
(degenerate sets rejected), the best 256 are verified on the grid by
simulated 1 mm slides in eight directions and ±5° turns, and the best set
that holds is used. Otherwise it falls back to a fence.

**Sparse fence.** Distance is measured *along* the fence band (Dijkstra), and
a cell is kept when `along mod pitch < coverage × pitch`. Euclidean spacing
was tried first and kept only about 25 % at a setting of 0.5; the geodesic
version matches the setting to within about 3 %. Pockets enclosed by the part
(holes) are always kept.

---

## 6. Evaluation

A separate height-map evaluator (kept in the session scratchpad, not the repo)
checked each jig against its part:

- **Fit:** footprint within bay + 0.3 mm.
- **Overlap:** anywhere the jig height exceeds the part's lower envelope.
  Measured independently of pocket clearance.
- **Play:** how far the part can slide (8 directions) or turn before touching
  the jig, with the part lifted 0.05 mm.
- **Watertight** and **single piece**.

### 6.1 Results on 76 parts

All five new methods: every jig is a single watertight piece, fits, has no
overlap, and holds its part both sideways and in rotation.

| Method | Median material (mm³) | Median worst play (mm) | Median yaw play (°) |
|--------|----------------------:|-----------------------:|--------------------:|
| `cradle` (baseline) | 15,255 | — | — |
| `nest` | 10,500 | 0.3 | 0.75 |
| `rib-nest` | 5,800 | 0.3 | 0.75 |
| `kinematic` | 4,600 | 0.4 | 1 |
| `tripod-fence` | 5,100 | 0.3 | 1 |
| `rib-nest-sparse` (0.5) | 5,100 | 0.3 | 0.75 |
| `rib-nest-sparse` (0.25) | 4,500 | 0.3 | 1 |

- `cradle`: 4 parts unheld sideways and 10 unheld in rotation; it took over
  900 s on the PipeBot models, against about 35 s for the new methods.
- `kinematic`: 31 parts got posts; 45 fell back to a fence.
- **Known cost:** the new STLs are 3–11 MB (the cradle's are about 0.3 MB)
  because of the fine stair-stepped surface. Coarser height steps (0.2 mm)
  saved only 4 %, so were reverted. Merging staircase edges would be the
  better fix.

### 6.2 Problems found and fixed during development

| Problem | Fix |
|---------|-----|
| Empty part shadow | The Tessellator returns metres in a local frame; wrote a separate world-frame mesher |
| Coplanar wrench sets passed as form closure | Minimum tetrahedron height check |
| Rectangular parts got pad margin 0 (COM on a diagonal) | Mix interior candidates in with hull points |
| Ribs grew under parallel-gripper jaws | Separate part ceiling from the keep-out ceiling |
| Towers under high overhangs | Stability-based support reach |
| Infinite volume | Explicit check for cells with no part overhead |
| 0.5 mm overlap on PipeBot wheel | Tessellator centroid fix (§4.4) |
| False collisions in the evaluator | Replaced point sampling with the height-map evaluator |
| Kinematic posts not holding (13 sideways, 6 yaw) | Contact-reach filter, simulated slide/turn verification, fence fallback |
| Footprint still 40.0 mm after oversize change | Grid pitch adjusted so footprint edges land on grid lines |
| Sparse fence under-covering | Geodesic spacing along the fence |

---

## 7. Stability analysis and assembly supports (discussion only)

**Current state: no physics simulation.** The checks are geometric:

- The centre of mass must lie inside the support triangle or hull with a
  margin, including the vacuum press point when known.
- Kinematic posts are verified by simulated slides and turns.
- The evaluator measures play and overlap.

Not covered: real mass distribution (uniform density is assumed), friction,
tipping under sideways loads, tilting, and dynamics such as vibration or the
robot bumping the part.

**Extending to assembly steps** (auto-generated supports, like print supports):

1. **Detect** unsupported parts at each step. Take contacts with the assembly
   below from the existing collision library, then either test the centre of
   mass against the contact hull or solve a small friction linear program
   (as in Mattikalli, Baraff and Khosla's assembly stability work, and
   Whiting et al. for masonry).
2. **Generate** supports with the terrain-jig machinery: a height map rising
   from the assembly's upper surface to the part's lower envelope, reusing
   pads, reach limits, keep-outs and the mesher.
3. **New problems:** print order (supports printed before the part is placed,
   using the existing print splitting), access for the gripper, nozzle and
   later parts, and whether supports stay or break away.

A full simulator (PyBullet, MuJoCo) would be a later addition for robustness
testing; it is slower and needs tuning.

**Suggested first step:** detection only. Run the stability check at every
assembly step and report which parts are unsupported, to see how often the
problem occurs before deciding how to generate supports.

---

## 8. Open items

- Reduce STL size (merge staircase faces).
- Decide whether to keep the `assembler_working` STLs in the repo.
- Kinematic method falls back to a fence for most parts; better post
  candidates (e.g. inside concave features) could raise that.
- Assembly-step stability detection (§7).
