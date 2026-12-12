#include "assembler/JigMethods.hpp"

#include "assembler/ARMSConfig.hpp"
#include "assembler/AdvancedCradleGenerator.hpp"
#include "assembler/CradleGenerator.hpp"
#include "assembler/JigGenerator.hpp"
#include "assembler/SparseCradleGenerator.hpp"
#include "assembler/SparseJigGenerator.hpp"
#include "assembler/TestCradleGenerator.hpp"
#include "assembler/TerrainJig.hpp"

// Two conventions exist among the generators:
//   * the cradle family moves the jig's centroid to JIG_CENTER_Z and returns
//     the part's height relative to that, so the part sits at JIG_CENTER_Z + r;
//   * JigGenerator and SparseJigGenerator return the part's world height directly.

const std::vector<JigMethod>& jigMethods()
{
    static const std::vector<JigMethod> methods = {
        {
            "cradle", "Cradle (convex hull pocket)",
            "Solid block with the part's convex hull cut in, stepped down to the shallowest stable depth",
            true,
            [](const JigRequest& r) {
                CradleGenerator g(r.name, r.shape, r.clearance_mm);
                g.setFingerSlots(r.finger_slots);
                return JIG_CENTER_Z + g.createSimpleNegative(r.bay_size, r.bay_index, r.output_dir);
            },
        },
        // ---- terrain jigs (TerrainJig.cpp, docs/jig_methods.md) ----
        {
            "nest", "Conformal nest",
            "Open frame; the part is supported across its underside and walled all round",
            true,
            [](const JigRequest& r) { return buildTerrainJig(r, TerrainJigStyle::ConformalNest); },
        },
        {
            "rib-nest", "Rib nest",
            "Open frame; conformal ribs under the part and a thin fence round it",
            true,
            [](const JigRequest& r) { return buildTerrainJig(r, TerrainJigStyle::RibNest); },
        },
        {
            "kinematic", "Kinematic locators",
            "Open frame; three support pads and four form-closure posts",
            true,
            [](const JigRequest& r) { return buildTerrainJig(r, TerrainJigStyle::Kinematic); },
        },
        {
            "tripod-fence", "Tripod and fence",
            "Open frame; three support pads and a thin fence round the part",
            true,
            [](const JigRequest& r) { return buildTerrainJig(r, TerrainJigStyle::TripodFence); },
        },
        {
            "rib-nest-sparse", "Rib nest, sparse fence",
            "As the rib nest, with the fence broken into segments (see --fence-coverage)",
            true,
            [](const JigRequest& r) { return buildTerrainJig(r, TerrainJigStyle::RibNestSparse); },
        },
        // ---- earlier generators ----
        {
            "ring-wall", "Ring wall",
            "Thin wall around the part's cross-section hull on a base plate",
            false,
            [](const JigRequest& r) {
                AdvancedCradleGenerator g(r.name, r.shape, r.clearance_mm);
                return JIG_CENTER_Z + g.createJig(r.bay_size, r.bay_index, r.output_dir);
            },
        },
        {
            "four-walls", "Four walls",
            "Base plate with four straight walls at its edges",
            false,
            [](const JigRequest& r) {
                SparseCradleGenerator g(r.name, r.shape, r.clearance_mm);
                return JIG_CENTER_Z + g.createJig(r.bay_size, r.bay_index, r.output_dir);
            },
        },
        {
            "four-pegs", "Four pegs",
            "Base plate with four tilted pegs at the part's outermost edges",
            false,
            [](const JigRequest& r) {
                TestCradleGenerator g(r.name, r.shape, r.clearance_mm);
                return JIG_CENTER_Z + g.createJig(r.bay_size, r.bay_index, r.output_dir);
            },
        },
        {
            "pins", "Support pins",
            "Base plate with chamfered pins under the part's horizontal edges",
            false,
            [](const JigRequest& r) {
                JigGenerator g(r.name, r.shape, r.clearance_mm);
                return static_cast<double>(g.createJig(r.bay_size, r.bay_index, r.output_dir));
            },
        },
        {
            "sampled-pins", "Sampled support pins",
            "Base plate with pins conforming to points sampled over the part",
            false,
            [](const JigRequest& r) {
                SparseJigGenerator g(r.name, r.shape);
                return static_cast<double>(g.createJig(r.bay_size, r.bay_index, r.output_dir));
            },
        },
    };
    return methods;
}

const JigMethod* findJigMethod(const std::string& key)
{
    for (const auto& m : jigMethods())
        if (m.key == key) return &m;
    return nullptr;
}

const std::string& defaultJigMethodKey()
{
    return jigMethods().front().key;
}
