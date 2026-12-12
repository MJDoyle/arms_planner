#ifndef JIG_METHODS_HPP
#define JIG_METHODS_HPP

#include <TopoDS_Shape.hxx>

#include <functional>
#include <string>
#include <vector>

// The jig generation methods the planner can use, behind one interface.
//
// Each generator class has its own conventions for where it writes its STL and
// for what the number it returns is measured from.  A method's `build` wraps one
// of them and normalises both, so the Assembler can treat every method alike.
//
// To add a method, write the generator and append an entry to the table in
// JigMethods.cpp.  It then appears in `arms-plan --list-jig-methods`, which
// is where the viewer's dropdown gets its options from.

struct JigRequest
{
    std::string  name;                 // part name; used in the STL file name
    TopoDS_Shape shape;                // part, centroid already at the bay position
    float        clearance_mm = 0.2f;  // running clearance in the pocket
    float        bay_size     = 0.0f;  // side of the square bay, mm
    int          bay_index    = 0;
    std::string  output_dir;           // where the jig STL goes, with trailing '/'
    // Solids to cut from the jig so gripper jaws can reach the part.  Only
    // honoured by methods with supports_finger_slots set.
    std::vector<TopoDS_Shape> finger_slots;
    // Where the tool will press on the part when picking it (world x, y), if
    // known.  A support layout should keep this inside its support polygon so
    // the press cannot tip the part.
    bool   has_press_point = false;
    double press_x = 0.0, press_y = 0.0;
    // For methods with a sparse fence: the fraction of the fence kept, from
    // near 0 (short stubs) to 1 (a continuous fence).
    double fence_coverage = 0.5;
};

struct JigMethod
{
    std::string key;           // command-line value, e.g. "cradle"
    std::string label;         // short human-readable name
    std::string description;   // one line
    bool supports_finger_slots = false;

    // Builds the jig, writes "<output_dir>jig_<name>_size_<s>_index_<i>.stl" in
    // world coordinates, and returns the world z (mm) at which the part's
    // centroid sits in it.
    std::function<double(const JigRequest&)> build;
};

// All methods, default first.
const std::vector<JigMethod>& jigMethods();

// The method with this key, or nullptr.
const JigMethod* findJigMethod(const std::string& key);

const std::string& defaultJigMethodKey();

#endif // JIG_METHODS_HPP
