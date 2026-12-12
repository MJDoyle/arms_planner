#ifndef TERRAIN_JIG_HPP
#define TERRAIN_JIG_HPP

#include "assembler/JigMethods.hpp"

// Terrain jigs: every jig is a height field over the slot.
//
// A jig that lets the part lift straight out, and that prints upward from its
// base plate with no overhangs, is exactly a height field: at each (x, y) there
// is solid from the slot floor up to some height H(x, y), and nothing above.
// (This is the lower half of a two-part mould that separates along +z — in
// castability terms its surface must be a terrain.)  Removal then only asks
// that H stay below the part wherever the part is overhead, with a horizontal
// clearance, and printability is automatic.
//
// So the jig is built on a grid over the slot.  The part's lower envelope sets
// an upper bound on H; a design decides where H should actually reach that
// bound (to support the part) or rise beside the part (to locate it).  The four
// styles below are four answers to that question.  See docs/jig_methods.md.

enum class TerrainJigStyle
{
    ConformalNest,   // supported across the underside, walled all round
    RibNest,         // conformal ribs underneath, thin fence round
    Kinematic,       // three pads underneath, four posts round
    TripodFence,     // three pads underneath, thin fence round
    RibNestSparse,   // as RibNest, with the fence broken into segments
};

struct TerrainJigParams
{
    double cell_mm         = 0.2;   // grid pitch
    double height_step_mm  = 0.1;   // heights rounded down to this
    double oversize_mm     = 0.3;   // footprint larger than the nominal slot size, in total:
                                    // the slots are slightly oversize and the jig is a push fit
    double corner_r_mm     = 5.0;   // slot corner radius
    double slot_depth_mm   = 5.0;
    double standoff_mm     = 1.0;   // part's lowest point above the tray surface
    // The base only has to span the slot and keep the jig in place: a rim at the
    // slot's full depth (the push fit) and a lattice of low bars tying everything
    // to it, rather than a solid plate.
    double rim_mm          = 2.0;   // width of the rim that locates in the slot
    double bar_mm          = 1.6;   // width of the base lattice bars
    double bar_h_mm        = 2.0;   // height of the base lattice bars
    double bar_pitch_mm    = 10.0;  // spacing of the base lattice
    double engage_frac     = 0.35;  // locating height as a fraction of part height...
    double engage_min_mm   = 2.0;   // ...clamped to this range
    double engage_max_mm   = 6.0;
    double lead_in_mm      = 1.0;   // 45-degree chamfer on locating faces
    double fence_mm        = 1.6;   // fence thickness
    double fence_pitch_mm  = 8.0;   // sparse fence: spacing of the segments along the outline
    double wall_band_mm    = 3.0;   // conformal nest: wall thickness round the part
    double rib_mm          = 1.0;   // rib thickness
    double rib_pitch_mm    = 6.0;
    double pad_r_mm        = 2.5;   // support pad radius
    double post_r_mm       = 2.0;   // locating post radius
};

// Builds the jig, writes its STL, and returns the world z of the part centroid.
double buildTerrainJig(const JigRequest& req, TerrainJigStyle style,
                       const TerrainJigParams& p = TerrainJigParams{});

#endif // TERRAIN_JIG_HPP
