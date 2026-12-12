# Jig generation: terrain jigs

This note explains the four jig methods built on `src/TerrainJig.cpp`: what they are
for, why they are built the way they are, and how they measured up. They are
selectable alongside the earlier generators (`arms-plan --list-jig-methods`, or the
Jig method dropdown in the viewer).

## Requirements

1. The jig fits a slot 5 mm deep and 40 x 40 mm or 60 x 60 mm.
2. It is printed, so less material is better.
3. The part lifts straight out upwards.
4. While in the jig the part is held, at least loosely, in the other directions:
   sideways, in rotation about the vertical, and against tipping.

## The idea: a jig is a terrain

Requirements 2 and 3 have the same answer.

- **Removal.** A body can be pulled off the jig straight upwards only if the jig
  never reaches over it. In the language of casting, the lower half of a two-part
  mould that separates vertically must be a *terrain*: one height for each point
  (x, y), with nothing above that height (Bose, Bremner and van Kreveld).
- **Printing.** A jig printed base-down needs no support material if nothing in it
  overhangs. Material that rises straight up from the base plate, with nothing
  above it, never overhangs.

So every jig here is a height map `H(x, y)` over the slot: solid from the slot floor
up to `H`, empty above. Any such jig prints without supports. It releases the part
upward as long as one condition holds: wherever the part is overhead, `H` stays
below the part's lowest surface there, at a horizontal distance of at least the
pocket clearance.

That turns jig design into a simpler question: given the ceiling that the part
imposes, where should the jig rise to meet it, and where should it rise beside it?
Each method is a different answer.

### Shared machinery

All four methods share these steps:

- **Part's underside.** The part is triangulated and, on a 0.2 mm grid, the lowest
  point of the part above each cell is found. Each triangle is clipped exactly
  against the cell's square, so thin features are never missed between samples.
- **Ceiling.** For each cell, take the minimum underside height over every cell
  within the pocket clearance. Jig material is never higher than this, so it keeps
  that horizontal clearance from anything above it.
- **Locating height.** Fences and posts rise to the part's local underside plus an
  engagement of 35 % of the part's height, clamped between 2 and 6 mm. They have
  a 1 mm 45-degree lead-in chamfer on the side facing the part, so a slightly
  misplaced part slides into place.
- **Base.** The footprint is 0.3 mm larger than the nominal 40 or 60 mm slot, for
  a push fit; the grid pitch is adjusted slightly so the edges land exactly there.
  The base only has to span the slot and keep the jig in place, so it is an open
  frame rather than a plate. A 2 mm rim fills the slot's full depth all round and
  makes the push fit. Inside it, bars 1.6 mm wide and 2 mm tall on a 10 mm square
  lattice tie the jig together. Any feature that misses the lattice, such as a pad
  or post, gets a bar to the nearest connected part, so every jig prints as one
  piece. Every method keeps the corner notch of the existing jigs.
- **Gripper channels.** For a part picked with the parallel gripper, the planner
  supplies the swept volume of each jaw. These are treated as extra ceilings: the
  jig never rises into a jaw's path. All four methods support this; of the earlier
  generators only the cradle does.
- **Holes become pins.** A through-hole is outside the part's shadow, so jig
  material may rise inside it. Fences and walls therefore grow a locating pin up
  through any hole near them, with no special-case code. This happens with mounting
  holes, axle holes and the like.
- **Output.** The height map is turned into a closed triangle mesh. Flat areas are
  merged, walls are subdivided so that every edge is shared by exactly two
  triangles, and cells that would touch only along a corner line are trimmed. The
  result is a valid closed mesh that slicers and mesh tools accept.
- **Where the part sits.** The part's lowest point is placed 1 mm above the tray
  surface. The method returns the height of the part's centre, which the planner
  records as its starting pose.

## The four methods

The methods span two choices: how the part is held up, and how it is held in
place sideways.

| Method | Held up by | Held sideways by |
|---|---|---|
| Conformal nest (`nest`) | its whole underside | a 3 mm wall all round |
| Rib nest (`rib-nest`) | a grid of ribs under it | a 1.6 mm fence all round |
| Kinematic locators (`kinematic`) | three pads | four posts |
| Tripod and fence (`tripod-fence`) | three pads | a 1.6 mm fence all round |

### Conformal nest

A solid plate; everywhere under the part the jig rises to touch its underside, and a
3 mm wall follows the outline. This is the most material and the firmest hold. It is
the reference the others are measured against, and the closest relative of the
existing cradle. Unlike the cradle, it follows the part's actual outline rather than
its convex hull. That matters for anything that is not convex: a gear's teeth, for
example, lock its rotation, which a hull cannot do.

The supports only reach as high above the part's lowest point as the part needs to
stand stably. The search tries 3, 6, 10, 15 and 25 mm and stops when the supported
area surrounds the centre of mass by at least 3 mm. Without this limit, a part with a
high overhang grows thin towers up to it.

### Rib nest

The same idea, made sparse. Ribs 1 mm thick on a 6 mm grid rise to touch the
underside, and a 1.6 mm fence follows the outline. Support is still spread over the
whole underside, which suits parts with irregular undersides, flexible parts and
boards. It uses about half the nest's material.

### Rib nest, sparse fence

The rib nest with its fence broken into segments. The **fence coverage** setting
(`--fence-coverage`, or the slider in the viewer's Jigs folder) is the fraction of
the fence kept: 1 is a continuous fence, 0.5 keeps half, 0.25 a quarter. Segments
repeat every 8 mm, so at 0.5 they are 4 mm long with 4 mm gaps.

Spacing is measured along the fence, not in a straight line, so a zig-zag outline
such as gear teeth is divided as evenly as a straight edge. The kept share matches
the setting to within a few percent. Pins rising through holes in the part are
always kept whole, since a pin cut into a crescent no longer locates.

Across the test models, every part was still held at 0.25 and 0.5, with the same
0.3 mm worst-direction play as the full fence. Median material was 5,100 mm³ at 0.5
and 4,500 mm³ at 0.25, against 5,800 mm³ for the continuous fence.

### Kinematic locators

Exact constraint, after the 3-2-1 principle and kinematic couplings (Slocum): use
the fewest contacts that pin the part down, each placed deliberately.

- **Three pads** under the part, placed so the centre of mass sits as far inside
  their triangle as possible. The pick point is included too when it is known, so
  pressing down to pick cannot tip the part. The search prefers the lowest areas of
  the underside so the pads stay short, and narrow parts fall back to smaller pads.
- **Four posts** around the outline. Four frictionless contacts are the minimum that
  can fix a part in the plane (Reuleaux; used for fixtures by Brost and Goldberg).
  The posts are chosen from candidates around the outline. Each set of four is
  scored by the Ferrari–Canny measure: how large a disturbance, in any combination
  of push and twist, the contacts can resist. The best-scoring set wins.

The contact score only sees the slope at each contact, not the curvature. On its
own it approves posts that a gear's teeth simply slide past, and posts set beside an
overhang that sit underneath it without touching. So the method checks the best
256 sets directly on the grid. It slides the part 1 mm in eight directions and turns
it 5 degrees each way, and keeps the first set that blocks every move. Posts are also
only considered where they rise above the part's underside just inside the contact.

When no set of posts passes, the method uses a fence instead. This is typical for
gears, parts that fill their slot, and small parts whose posts lack leverage against
turning. When no three pads hold the part stably, it uses ribs instead. Both cases
are logged. Across the test models, 31 of 76 parts got posts and 45 got a fence.

### Tripod and fence

The three pads of the kinematic method with the fence of the rib nest. Support is
well-defined, and the fence follows the outline, so it is robust to rough placement
and locks the rotation of toothed or irregular parts. In testing it was the only
method that held every part in rotation. Its material use is between the rib nest
and the kinematic method.

## How they compare

All four methods were run on every model in `input_models/` in jigs-only mode: 76
parts across the 13 models that have parts to hold. The existing cradle was run as a
baseline and finished 11 of those models within a 15-minute limit per model.

Each jig was checked against the part's own mesh, using the fact that every jig is a
height map. A height-map jig touches the part exactly where its height exceeds the
part's underside, and moving the part just moves its underside. The checks are:

- **Overlap:** the most the jig reaches into the part at rest. This is also the
  removal test: if there is no overlap, nothing in the jig is above the part.
- **Play:** the furthest the part can slide before it meets the jig, in each of eight
  directions, and the furthest it can turn about its centre of mass. Unlimited means
  it is not held within 5 mm or 45 degrees.

| Method | Jigs | Fit the slot | Overlap at rest | Median material (mm³) | Worst sideways play, median (mm) | Turn play, median (°) | Not held |
|---|---|---|---|---|---|---|---|
| Cradle (existing) | 56 | 56 | 6 | 15,300 | 0.2 | 0.5 | 4 sideways, 10 turning |
| Conformal nest | 76 | 76 | 0 | 10,500 | 0.3 | 0.75 | 0 |
| Rib nest | 76 | 76 | 0 | 5,800 | 0.3 | 0.75 | 0 |
| Rib nest, sparse fence (0.5) | 76 | 76 | 0 | 5,100 | 0.3 | 0.75 | 0 |
| Rib nest, sparse fence (0.25) | 76 | 76 | 0 | 4,500 | 0.3 | 1 | 0 |
| Kinematic locators | 76 | 76 | 0 | 4,600 | 0.4 | 1 | 0 |
| Tripod and fence | 76 | 76 | 0 | 5,100 | 0.3 | 1 | 0 |

"Fit the slot" means no wider than the slot plus the 0.3 mm push-fit allowance.
The kinematic figures mix its two outcomes: 31 jigs with posts and 45 that fell back
to a fence.

What the numbers say:

- **Everything is held, nothing is overlapped.** Every new jig fits its slot, has no
  material above or inside the part, and holds it within 1 mm sideways and a few
  degrees in rotation.
- **Material.** The sparse methods use 60 to 70 % less than the cradle, and even the
  nest uses about 30 % less. The open-frame base alone saved 16 to 27 % (median, by
  method) over the earlier solid plate and floor. The rim is now the largest single
  use of material in a sparse jig, about 1,500 mm³ on a 40 mm slot.
- **Play.** The new jigs allow a little more play than the cradle, about 0.3 mm
  against 0.2 mm. That follows from the lead-in chamfer and the extra cell of
  clearance the grid adds, and is the price of easy loading. Lowering the lead-in or
  the cell size tightens it.
- **The cradle** lets ten
  gears and round parts turn, and four parts slide. Its overlap and play figures are
  approximate, because its pocket is not strictly a height map. It also took more
  than 15 minutes on each PipeBot model and was stopped, so those models are missing
  from its row; the new methods took about 35 seconds on them.
- **File size.** The new jigs are 3 to 11 MB per STL against 0.3 MB for the cradle,
  because their edges follow a 0.2 mm grid. Slicers cope, but the viewer loads them
  more slowly. Merging the staircase edges into straight runs would shrink them.

Which to use, as a starting point: **tripod and fence** as the general default, since
it held every part with little material; **kinematic** where material or print time
matters and posts can hold the part (it falls back to a fence when they cannot); **rib nest** for boards and parts with
irregular or flexible undersides; **nest** when a part must be held as firmly as
possible.

## Assumptions to confirm

These are built into the new methods as parameters in `TerrainJigParams`. Each is a
guess where I had nothing to go on. (The slot size is confirmed: the slots are
slightly larger than nominal and the jig is a push fit, so the footprint is 0.3 mm
larger than 40 or 60 mm, as the cradle's is.)

- **Slot floor.** The jig's underside is at `JIG_CENTER_Z - JIG_HEIGHT / 2`, the same
  as the cradle's.
- **Notch.** The corner notch is copied from the cradle, 2 mm deep. I assumed it is
  for prying the jig out.
- **Centre of mass.** This assumes uniform density. A motor's real centre of mass may
  differ, and the pad layout only allows for a few millimetres of error.
- **Print settings.** Ribs and fences are sized for the 0.25 mm nozzle in the slicer
  configuration: 1 mm ribs are four lines, 1.6 mm fences six.

## Ideas considered and not pursued

- **Snap-fit fixtures** (Tsabar, Halperin and others), which hold a part by elastic
  deformation. They hold well, but a vacuum pick cannot pull against a snap.
- **Elastic averaging**: many compliant fingers instead of a few rigid contacts. It
  could improve repeatability, but thin flexures are unreliable on FDM printers.
- **Lattice infill.** The slicer already fills solid regions sparsely, so a lattice
  in the design would save little.

## References

- R. Brost and K. Goldberg, "A complete algorithm for designing planar fixtures using
  modular components," IEEE Trans. Robotics and Automation 12(1), 1996.
- C. Ferrari and J. Canny, "Planning optimal grasps," ICRA 1992.
- P. Bose, D. Bremner and M. van Kreveld, "Determining the castability of simple
  polyhedra," Algorithmica, 1997.
- A. Slocum, "Kinematic couplings: a review of design principles and applications,"
  Int. J. Machine Tools and Manufacture 50(4), 2010.
- T. Tsabar et al., "Optimized synthesis of snapping fixtures," 2019.
- P. Felzenszwalb and D. Huttenlocher, "Distance transforms of sampled functions,"
  Theory of Computing 8, 2012 (the distance transform used for fences and posts).
