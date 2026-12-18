#include "RRT.h"
#include "Options.h"
#include "status.h"
#include "utils.h"

#include "vis/VisExport.h"
#include "statespace/2d/State2DVisTraits.h"
#include "statespace/floater/StateFloaterVisTraits.h"
#include "statespace/racer/StateRacerVisTraits.h"

#include "statespace/2d/State2D.h"
#include "statespace/2d/State2DMath.h"
#include "statespace/2d/State2DElevationMath.h"
#include "statespace/2d/Map2D.h"

#include "statespace/3d/State3D.h"
#include "statespace/3d/State3DMath.h"
#include "statespace/3d/Map3D.h"
#include "statespace/3d/Map3DRender.h"

#include "statespace/floater/StateFloater.h"
#include "statespace/floater/StateFloaterMath.h"
#include "statespace/floater/MapFloater.h"

#include "statespace/racer/StateRacer.h"
#include "statespace/racer/StateRacerMath.h"
#include "statespace/racer/MapRacer.h"
#include "statespace/racer/ModelRacer.h"

#include <iostream>
#include <cstring>
#include <chrono>

using namespace std;
using namespace std::chrono;

// Writes the run out for the interactive viewer, if the caller asked for one.  Each scenario
// supplies its own map image and the affine that lines the image up with the plot, because only
// the scenario knows which way up its map is: 2D and floater index image rows top-down, racer
// flips them.
template <class State, class StateMath>
void write_vis_file(RRT<State, StateMath>* rrt, StateMath* state_math, const Options& opt,
                    const char* scenario, const std::string& map_png,
                    float origin_x, float origin_y, float step_x, float step_y,
                    int edge_samples) {
    std::string path = opt.visPathFor(scenario);
    if (!path.empty()) {
        // mkpath makes every component a directory, so it gets the parent rather than the file.
        size_t slash = path.find_last_of('/');
        if (slash != std::string::npos && slash > 0) {
            mkpath(path.substr(0, slash).c_str(), 0755);
        }

        VisExportOptions options;
        options.path = path;
        options.scenario = scenario;
        options.map_png = map_png;
        options.map_origin_x = origin_x;
        options.map_origin_y = origin_y;
        options.map_step_x = step_x;
        options.map_step_y = step_y;
        options.edge_samples = opt.visEdgeSamplesOr(edge_samples);

        std::string error = "";
        if (visExport(rrt, state_math, options, &error)) {
            cout << "  viewer file: " << path << endl;
        }
        else {
            cerr << "  viewer file failed: " << error << endl;
        }
    }
}

void main_2d_walls(const Options& opt) {
    Map2D map("maps/2d/walls.png");
    State2DMath state_math(1);
    state_math.setMap(&map);
    RRT<State2D,State2DMath> rrt(&state_math);
    State2D start{10*5, 215*5};
    State2D goal(275*5, 15*5);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, opt.goalThresholdOr(1));
    rrt.configureSampling(opt.samplesOr(5001), false);
    rrt.configureThreads(opt.threadsOr(1));
    rrt.configureGoalBias(opt.goalBiasOr(5));
    rrt.configureRewiring(opt.rewirePassesOr(10) > 0, 5, opt.rewirePassesOr(10));
    rrt.run();
    cout << "2d Walls: Final path cost: " << rrt.getGoalCost() << ", nodes: " << rrt.getNodeCount() << endl;
    write_vis_file(&rrt, &state_math, opt, "2d_walls", "maps/2d/walls.png", 0, 0, 1, 1, 2);
}

void main_2d_field(const Options& opt) {
    Map2D map("maps/2d/field.png");
    State2DMath state_math(10);
    state_math.setMap(&map);
    RRT<State2D,State2DMath> rrt(&state_math);
    State2D start{50, 950};
    State2D goal(950, 50);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, opt.goalThresholdOr(1));
    rrt.configureSampling(opt.samplesOr(5001), false);
    rrt.configureThreads(opt.threadsOr(1));
    rrt.configureGoalBias(opt.goalBiasOr(5));
    rrt.configureRewiring(opt.rewirePassesOr(10) > 0, 5, opt.rewirePassesOr(10));
    rrt.run();
    cout << "2D Field: Final path cost: " << rrt.getGoalCost() << ", nodes: " << rrt.getNodeCount() << endl;
    write_vis_file(&rrt, &state_math, opt, "2d_field", "maps/2d/field.png", 0, 0, 1, 1, 2);
}

void main_2d_elevation(const Options& opt) {
    Map2D map("maps/2d/elevation.png");
    State2DElevationMath state_math(1000);
    state_math.setMap(&map);
    RRT<State2D,State2DElevationMath> rrt(&state_math);
    State2D start{50, 50};
    State2D goal(550, 550);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, opt.goalThresholdOr(1));
    rrt.configureSampling(opt.samplesOr(10001), false);
    rrt.configureThreads(opt.threadsOr(1));
    rrt.configureGoalBias(opt.goalBiasOr(5));
    rrt.configureRewiring(opt.rewirePassesOr(10) > 0, 5, opt.rewirePassesOr(10));
    rrt.run();
    cout << "2D Elevation: Final path cost: " << rrt.getGoalCost() << ", nodes: " << rrt.getNodeCount() << endl;
    write_vis_file(&rrt, &state_math, opt, "2d_elevation", "maps/2d/elevation.png", 0, 0, 1, 1, 2);
}

void main_3d(const Options& opt) {
    Map3D map_3d("maps/3d/test1.txt");
    State3DMath state_math_3d(1);
    state_math_3d.setMap(&map_3d);
    RRT<State3D,State3DMath> rrt(&state_math_3d);
    State3D start_3d{5, 5, 5};
    State3D goal_3d(95, 95, 95);
    rrt.setStartState(&start_3d);
    rrt.setGoalState(&goal_3d, opt.goalThresholdOr(5));
    rrt.configureSampling(opt.samplesOr(20001), true);
    rrt.configureThreads(opt.threadsOr(1));
    rrt.configureRewiring(opt.rewirePassesOr(10) > 0, 25, opt.rewirePassesOr(10));

    // 3D is the one state space the interactive viewer cannot show, so it keeps a renderer.  It
    // runs from here rather than from inside the engine: the engine offers a labelled progress
    // callback and knows nothing about what a caller does with it.
    std::string output_3d = "output/3d/";
    if (opt.debugOutputOr(true)) {
        mkpath(output_3d.c_str(), 0755);
        rrt.configureProgressCallback([&](const std::string& label) {
            map_3d.configureVis(640, 480);
            map3dRenderRun(&rrt, &map_3d, output_3d + label);
        });
    }

    rrt.run();
    if (opt.debugOutputOr(true)) {
        map_3d.renderFinalVis(output_3d + "video");
    }
    cout << "3D: Final path cost: " << rrt.getGoalCost() << ", nodes: " << rrt.getNodeCount() << endl;
}

void main_floater(const Options& opt) {
    MapFloater map("maps/floater/floater.png", 300);
    StateFloaterMath state_math(20, 1);
    state_math.setMap(&map);
    RRT<StateFloater,StateFloaterMath> rrt(&state_math);
    StateFloater start{50, 550, 0};
    StateFloater goal(950, 50, 0);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, opt.goalThresholdOr(10));
    rrt.configureSampling(opt.samplesOr(20001), false);
    rrt.configureThreads(opt.threadsOr(1));
    rrt.configureRewiring(opt.rewirePassesOr(2) > 0, 5, opt.rewirePassesOr(2));
    rrt.run();
    cout << "Floater: Final path cost: " << rrt.getGoalCost() << ", nodes: " << rrt.getNodeCount() << endl;
    write_vis_file(&rrt, &state_math, opt, "floater", "maps/floater/floater.png", 0, 0, 1, 1, 12);
}

// Both racer scenarios, which differ only in where the finish is and what they are called.  The
// car, the table and the track are the same, so sharing them keeps the two from drifting apart:
// a change to the model would otherwise have to be made twice and verified twice.
void run_racer(const Options& opt, const char* scenario, StateRacer goal, int default_samples) {
    MapRacer map("maps/racer/lagunaseca.png");
    ModelRacer model(150, 30, 2, 0.1, 0.0012, 0.001);
    StateRacerMath state_math;
    state_math.setMax(60, 2);
    // Lateral x forward cell counts.  The table only spans the region the car can actually reach
    // (forward 0 to V_MAX*T_MAX, lateral a few units either side), so these are sized to give
    // roughly 0.2-unit cells on both axes.  Finer was measured to be worse: the control sweep
    // cannot fill a finer grid contiguously, so gaps open inside the reachable set.
    state_math.setRes(20, 75, 600);
    state_math.setSteps(20, 40, 80, 250);
    state_math.setLutSearchRadius(opt.lutSearchRadiusOr(8));
    state_math.setThreads(opt.threadsOr(1));
    state_math.setModel(&model);
    state_math.setVis(std::string("output/") + scenario + "/math/");
    state_math.setMap(&map);
    RRT<StateRacer,StateRacerMath> rrt(&state_math);
    StateRacer start{350, 35, 0, -M_PI_2};
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, opt.goalThresholdOr(10));
    rrt.configureSampling(opt.samplesOr(default_samples), false);
    rrt.configureThreads(opt.threadsOr(1));
    // Rewiring is off, and has to be: racer's speed and heading come from the transition that
    // reached a node, and rewiring replaces that transition without recomputing them.  Measured
    // over 6000 samples with it on, single edges turned up to 597 degrees against a model ceiling
    // of 229, and the arc from a node's parent ended up to 312 units per second of travel away
    // from the node itself.  With it off both sit exactly at their physical bounds, the tree
    // reaches further round the circuit, and the run is faster.
    rrt.configureRewiring(opt.rewirePassesOr(0) > 0, 5, opt.rewirePassesOr(0));
    rrt.run();
    cout << scenario << ": Final path cost: " << rrt.getGoalCost()
         << ", nodes: " << rrt.getNodeCount() << endl;
    // The racer map reads +y up while the image stores rows top-down, so the vertical step is
    // negative and the origin sits on the last row.  getBounds reports the image height.
    StateRacer map_min, map_max;
    map.getBounds(&map_min, &map_max);
    float bound_x = 0;
    float bound_y = 0;
    VisTraits<StateRacer>::plane(map_max, &bound_x, &bound_y);
    write_vis_file(&rrt, &state_math, opt, scenario, "maps/racer/lagunaseca.png",
                   0, bound_y, 1, -1, 12);
}

// The finish is forty units behind the start line, so reaching it means a full lap of the circuit.
void main_racer(const Options& opt) {
    run_racer(opt, "racer", StateRacer(390, 35, 0, -M_PI_2), 1000);
}

// The same circuit stopping a quarter of the way round, at the middle of the left-hand section, so
// a test run finishes in a fraction of the samples a lap needs.  The position is taken from the
// centre of the track at that height, and it sits at fraction 0.251 of a measured full lap: the
// racing line of a completed 200000-sample run passes 0.6 units from it after 731 of its 2912
// units.  The heading is along the track there, which runs up and to the left.
void main_racer_short(const Options& opt) {
    run_racer(opt, "racer_short", StateRacer(78, 377, 0, -0.70), 20000);
}

int main(int argc, char* argv[]) {
    Options opt;
    if (!opt.parse(argc, argv)) {
        return 1;
    }
    if (opt.help) {
        opt.printUsage(argv[0]);
        return 0;
    }

    status_enable(!opt.no_status);

    srand(opt.seedOr(1));

    auto start = high_resolution_clock::now();

    if (opt.wants("2d_walls")) {
        status_begin("2d_walls");
        main_2d_walls(opt);
        status_finish();
    }
    if (opt.wants("2d_field")) {
        status_begin("2d_field");
        main_2d_field(opt);
        status_finish();
    }
    if (opt.wants("2d_elevation")) {
        status_begin("2d_elevation");
        main_2d_elevation(opt);
        status_finish();
    }
    if (opt.wants("3d")) {
        status_begin("3d");
        main_3d(opt);
        status_finish();
    }
    if (opt.wants("floater")) {
        status_begin("floater");
        main_floater(opt);
        status_finish();
    }
    if (opt.wants("racer")) {
        status_begin("racer");
        main_racer(opt);
        status_finish();
    }
    if (opt.wants("racer_short")) {
        status_begin("racer_short");
        main_racer_short(opt);
        status_finish();
    }

    auto finish = high_resolution_clock::now();
    auto elapsed = duration_cast<milliseconds>(finish - start);
    cout << "Elapsed time: " << ((double)elapsed.count()/1000) << endl;

    return 0;
}