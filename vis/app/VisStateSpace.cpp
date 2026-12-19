#include "VisStateSpace.h"

// Each extension lives in its own translation unit and is reached only through these.
VisStateSpaceExt* visCreate2DExt();
VisStateSpaceExt* visCreateRacerExt();
VisStateSpaceExt* visCreateFloaterExt();
VisStateSpaceExt* visCreate3DExt();

void VisStateSpaceExt::describeNode(const VisData&, int, std::vector<std::string>&) const {}
void VisStateSpaceExt::describeRun(const VisData&, std::vector<std::string>&) const {}
int VisStateSpaceExt::overlayCount() const { return 0; }
const char* VisStateSpaceExt::overlayName(int) const { return ""; }
const char* VisStateSpaceExt::overlayHelp(int) const { return ""; }
void VisStateSpaceExt::buildOverlay(const VisData&, int, double, VisGeometry&) const {}
bool VisStateSpaceExt::overlayIsPoints(int) const { return false; }

namespace {

// Stands in for a state space this build has never heard of.  The run still displays under the
// common layer, which is the whole point of keeping the extensions optional.
class VisUnknownExt : public VisStateSpaceExt {

public:
    explicit VisUnknownExt(const std::string& _name) : label(_name.empty() ? "unknown" : _name) {}
    const char* name() const override { return label.c_str(); }

private:
    std::string label;

};

}

VisStateSpaceExt* visCreateStateSpaceExt(const std::string& statespace) {
    VisStateSpaceExt* ext = nullptr;
    if (statespace == "2d") {
        ext = visCreate2DExt();
    }
    else if (statespace == "racer") {
        ext = visCreateRacerExt();
    }
    else if (statespace == "floater") {
        ext = visCreateFloaterExt();
    }
    else if (statespace == "3d") {
        ext = visCreate3DExt();
    }
    else {
        ext = new VisUnknownExt(statespace);
    }
    return ext;
}
