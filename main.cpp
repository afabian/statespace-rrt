#include "RRT.h"
#include "Options.h"
#include "Scenario.h"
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
#include <vector>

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

namespace {

// Reports the result the same way for every scenario, and the way tools/regression.py parses.
template <class State, class StateMath>
void report(const Scenario& scenario, RRT<State, StateMath>& rrt) {
    cout << scenario.name << ": Final path cost: " << rrt.getGoalCost()
         << ", nodes: " << rrt.getNodeCount() << endl;
}

// The engine settings every scenario has, with a command-line override winning over the file.
template <class State, class StateMath>
void configure_engine(RRT<State, StateMath>& rrt, const Scenario& scenario, const Options& opt,
                      State* start, State* goal) {
    rrt.setStartState(start);
    rrt.setGoalState(goal, opt.goalThresholdOr((float)scenario.number("engine.goal_threshold_pct", 1)));
    rrt.configureSampling(opt.samplesOr((int)scenario.number("engine.samples", 5001)),
                          scenario.flag("engine.allow_costly_nodes", false));
    rrt.configureThreads(opt.threadsOr(1));
    rrt.configureGoalBias(opt.goalBiasOr((float)scenario.number("engine.goal_bias_pct", 0)));
    int passes = opt.rewirePassesOr((int)scenario.number("engine.rewire_passes", 0));
    rrt.configureRewiring(passes > 0,
                          (float)scenario.number("engine.rewire_neighborhood_pct", 5), passes);
}

// Both 2D variants, which differ only in which math decides what a unit of travel costs.
template <class Math>
void run_2d(const Scenario& scenario, const Options& opt) {
    Map2D map(scenario.map);
    Math state_math((float)scenario.number("math.cost_scale", 1));
    state_math.setMap(&map);
    RRT<State2D, Math> rrt(&state_math);

    State2D start(scenario.number("start.x", 0), scenario.number("start.y", 0));
    State2D goal(scenario.number("goal.x", 0), scenario.number("goal.y", 0));
    configure_engine(rrt, scenario, opt, &start, &goal);

    rrt.run();
    report(scenario, rrt);
    write_vis_file(&rrt, &state_math, opt, scenario.name.c_str(), scenario.map, 0, 0, 1, 1, 2);
}

void run_3d(const Scenario& scenario, const Options& opt) {
    Map3D map(scenario.map);
    State3DMath state_math((float)scenario.number("math.cost_scale", 1));
    state_math.setMap(&map);
    RRT<State3D, State3DMath> rrt(&state_math);

    State3D start(scenario.number("start.x", 0), scenario.number("start.y", 0),
                  scenario.number("start.z", 0));
    State3D goal(scenario.number("goal.x", 0), scenario.number("goal.y", 0),
                 scenario.number("goal.z", 0));
    configure_engine(rrt, scenario, opt, &start, &goal);

    // 3D is the one state space the interactive viewer cannot show, so it keeps a renderer.  It
    // runs from here rather than from inside the engine: the engine offers a labelled progress
    // callback and knows nothing about what a caller does with it.
    std::string output = "output/" + scenario.name + "/";
    int width = (int)scenario.number("render.width", 640);
    int height = (int)scenario.number("render.height", 480);
    if (opt.debugOutputOr(true)) {
        mkpath(output.c_str(), 0755);
        rrt.configureProgressCallback([&](const std::string& label) {
            map.configureVis(width, height);
            map3dRenderRun(&rrt, &map, output + label);
        });
    }

    rrt.run();
    if (opt.debugOutputOr(true)) {
        map.renderFinalVis(output + "video");
    }
    report(scenario, rrt);
}

void run_floater(const Scenario& scenario, const Options& opt) {
    MapFloater map(scenario.map, (float)scenario.number("math.accel_scale", 300));
    StateFloaterMath state_math((float)scenario.number("math.max_velocity", 20),
                                (float)scenario.number("math.max_accel", 1));
    state_math.setMap(&map);
    RRT<StateFloater, StateFloaterMath> rrt(&state_math);

    StateFloater start(scenario.number("start.t", 0), scenario.number("start.y", 0),
                       scenario.number("start.vy", 0));
    StateFloater goal(scenario.number("goal.t", 0), scenario.number("goal.y", 0),
                      scenario.number("goal.vy", 0));
    configure_engine(rrt, scenario, opt, &start, &goal);

    rrt.run();
    report(scenario, rrt);
    write_vis_file(&rrt, &state_math, opt, scenario.name.c_str(), scenario.map, 0, 0, 1, 1, 12);
}

void run_racer(const Scenario& scenario, const Options& opt) {
    MapRacer map(scenario.map);
    ModelRacer model((float)scenario.number("model.gas_strength", 150),
                     (float)scenario.number("model.brake_strength", 30),
                     (float)scenario.number("model.steering_strength", 2),
                     (float)scenario.number("model.steering_friction", 0.1),
                     (float)scenario.number("model.air_strength", 0.0012),
                     (float)scenario.number("model.dt_internal", 0.001));

    StateRacerMath state_math;
    state_math.setMax((float)scenario.number("table.v_max", 60),
                      (float)scenario.number("table.t_max", 2));
    state_math.setRes((int)scenario.number("table.v_res", 20),
                      (int)scenario.number("table.lateral_res", 75),
                      (int)scenario.number("table.forward_res", 600));
    state_math.setSteps((int)scenario.number("table.v_steps", 20),
                        (int)scenario.number("table.a_steps", 40),
                        (int)scenario.number("table.s_steps", 80),
                        (int)scenario.number("table.t_steps", 250));
    state_math.setLutSearchRadius(opt.lutSearchRadiusOr((int)scenario.number("table.search_radius", 8)));
    state_math.setThreads(opt.threadsOr(1));
    state_math.setModel(&model);
    state_math.setVis("output/" + scenario.name + "/math/");
    state_math.setMap(&map);

    RRT<StateRacer, StateRacerMath> rrt(&state_math);
    StateRacer start(scenario.number("start.x", 0), scenario.number("start.y", 0),
                     scenario.number("start.v", 0), scenario.number("start.h", 0));
    StateRacer goal(scenario.number("goal.x", 0), scenario.number("goal.y", 0),
                    scenario.number("goal.v", 0), scenario.number("goal.h", 0));
    configure_engine(rrt, scenario, opt, &start, &goal);

    rrt.run();
    report(scenario, rrt);

    // The racer map reads +y up while the image stores rows top-down, so the vertical step is
    // negative and the origin sits on the last row.  getBounds reports the image height.
    StateRacer map_min, map_max;
    map.getBounds(&map_min, &map_max);
    float bound_x = 0;
    float bound_y = 0;
    VisTraits<StateRacer>::plane(map_max, &bound_x, &bound_y);
    write_vis_file(&rrt, &state_math, opt, scenario.name.c_str(), scenario.map,
                   0, bound_y, 1, -1, 12);
}

// Which plug-in runs this scenario.  The set of state spaces is still fixed when the program is
// compiled, because the engine is templated on them and that is the point of the design; what a
// scenario file chooses is which of them to use and with what.
bool run_scenario(const Scenario& scenario, const Options& opt) {
    bool known = true;
    if (scenario.statespace == "2d") {
        run_2d<State2DMath>(scenario, opt);
    }
    else if (scenario.statespace == "2d_elevation") {
        run_2d<State2DElevationMath>(scenario, opt);
    }
    else if (scenario.statespace == "3d") {
        run_3d(scenario, opt);
    }
    else if (scenario.statespace == "floater") {
        run_floater(scenario, opt);
    }
    else if (scenario.statespace == "racer") {
        run_racer(scenario, opt);
    }
    else {
        known = false;
    }
    return known;
}

}

int main(int argc, char* argv[]) {
    Options opt;
    if (!opt.parse(argc, argv)) {
        return 1;
    }

    // Scenarios are files, discovered rather than compiled in, so the program has to read them
    // before it can say what it is able to run.
    std::vector<Scenario> scenarios;
    std::vector<std::string> files = Scenario::discover(opt.scenario_root);
    for (size_t i = 0; i < files.size(); i++) {
        Scenario scenario;
        std::string error = "";
        if (!scenario.load(files[i], &error)) {
            cerr << error << endl;
            return 1;
        }
        scenarios.push_back(scenario);
    }

    if (opt.help) {
        opt.printUsage(argv[0]);
        cout << "\n  scenarios found under " << opt.scenario_root << ":\n";
        for (size_t i = 0; i < scenarios.size(); i++) {
            cout << "    " << scenarios[i].name << "  (" << scenarios[i].statespace << ", "
                 << scenarios[i].file << ")\n";
        }
        return 0;
    }

    status_enable(!opt.no_status);
    srand(opt.seedOr(1));

    auto start = high_resolution_clock::now();

    int ran = 0;
    for (size_t i = 0; i < scenarios.size(); i++) {
        const Scenario& scenario = scenarios[i];
        if (!opt.wants(scenario.name.c_str())) {
            continue;
        }
        status_begin(scenario.name);
        if (!run_scenario(scenario, opt)) {
            status_finish();
            cerr << scenario.file << ": no state space called '" << scenario.statespace << "'" << endl;
            return 1;
        }
        status_finish();
        ran++;

        // A key the state space never asked for is almost always a typo, and silently running with
        // a default instead is the failure that wastes an afternoon.
        std::vector<std::string> unread = scenario.unreadKeys();
        for (size_t k = 0; k < unread.size(); k++) {
            cerr << scenario.file << ": nothing read '" << unread[k] << "'" << endl;
        }
    }

    if (ran == 0) {
        cerr << "no scenario named '" << opt.scenario << "'.  Known:";
        for (size_t i = 0; i < scenarios.size(); i++) {
            cerr << " " << scenarios[i].name;
        }
        cerr << endl;
        return 1;
    }

    auto finish = high_resolution_clock::now();
    auto elapsed = duration_cast<milliseconds>(finish - start);
    cout << "Elapsed time: " << ((double)elapsed.count()/1000) << endl;

    return 0;
}
