cmake_minimum_required(VERSION 3.16)
project(rrt)

set(CMAKE_CXX_STANDARD 14)

include_directories(.)

# motion/ is a symlink to ../../maverick/code/libs/core/motion, so the solver library tracks
# maverick rather than being vendored here.  The floater state space is its only consumer.  Fail
# early and clearly if the maverick checkout is not a sibling of this repository, because
# otherwise the error is a confusing cascade of missing headers.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/motion/Motion1DInterfaceSingle.h")
    message(FATAL_ERROR
        "motion/ does not resolve.  It is a symlink to ../../maverick/code/libs/core/motion; "
        "either check maverick out alongside this repository, or repoint the symlink.")
endif()

find_package(PNG REQUIRED)
include_directories(${PNG_INCLUDE_DIR})

# .tpp files hold template member definitions and are #included by their header.  They are
# listed per target so they show up in IDEs, but must never be compiled as translation units:
# doing so emits nothing, and would turn any non-template definition added to one of them into
# a duplicate-symbol error in every translation unit that includes the header.
set(RRT_TEMPLATE_SOURCES
        RRT.tpp
        RRT_Sampling.tpp
        RRT_Rewire.tpp
        RRT_Output.tpp
        RRTGraph.tpp
        statespace/2d/State2DMathBase.tpp
)
set_source_files_properties(${RRT_TEMPLATE_SOURCES} PROPERTIES HEADER_FILE_ONLY ON)

add_executable(main
        RRTGraph.tpp
        RRTGraph.h
        main.cpp
        RRT.tpp
        RRT_Rewire.tpp
        RRT_Sampling.tpp
        RRT_Output.tpp
        RRT.h
        utils.cpp
        utils.h
        Options.cpp
        Options.h
        statespace/2d/State2D.cpp
        statespace/2d/State2D.h
        statespace/2d/State2DMathBase.h
        statespace/2d/State2DMathBase.tpp
        statespace/2d/State2DMath.cpp
        statespace/2d/State2DMath.h
        statespace/2d/State2DElevationMath.cpp
        statespace/2d/State2DElevationMath.h
        statespace/2d/Map2DVis.cpp
        statespace/2d/Map2D.cpp
        statespace/2d/Map2D.h
        statespace/3d/State3D.cpp
        statespace/3d/State3D.h
        statespace/3d/State3DMath.cpp
        statespace/3d/State3DMath.h
        statespace/3d/Map3DVis.cpp
        statespace/3d/Map3D.cpp
        statespace/3d/Map3D.h
        statespace/floater/StateFloater.cpp
        statespace/floater/StateFloater.h
        statespace/floater/StateFloaterMath.cpp
        statespace/floater/StateFloaterMath.h
        statespace/floater/MapFloater.cpp
        statespace/floater/MapFloater.h
        statespace/floater/MapFloaterVis.cpp
        statespace/racer/MapRacer.cpp
        statespace/racer/MapRacerVis.cpp
        statespace/racer/MapRacer.h
        statespace/racer/StateRacer.cpp
        statespace/racer/StateRacer.h
        statespace/racer/StateRacerMath.cpp
        statespace/racer/StateRacerMath.h
        statespace/racer/StateRacerMathVis.cpp
        statespace/racer/StateRacerMathVis.h
        statespace/racer/ModelRacer.cpp
        statespace/racer/ModelRacer.h
        statespace/racer/ModelRacerEdgeCost.h
        motion/Motion1DInterfaceSingle.h
        motion/Motion1DInterfaceDouble.h
        motion/Motion1DPositionVelocitySingle.cpp
        motion/Motion1DPositionVelocitySingle.h
        motion/Motion1DPositionVelocityDouble.cpp
        motion/Motion1DPositionVelocityDouble.h
        motion/Motion1DPositionVelocityAccelSingle.cpp
        motion/Motion1DPositionVelocityAccelSingle.h
        motion/Motion1DPositionVelocityAccelDouble.cpp
        motion/Motion1DPositionVelocityAccelDouble.h
        motion/Motion1DPositionVelocitySingleTimed.cpp
        motion/Motion1DPositionVelocitySingleTimed.h
        motion/Motion1DPositionVelocityDoubleTimed.cpp
        motion/Motion1DPositionVelocityDoubleTimed.h
        motion/Motion1DPositionVelocityAccelSingleTimed.cpp
        motion/Motion1DPositionVelocityAccelSingleTimed.h
        motion/Motion1DPositionVelocityAccelDoubleTimed.cpp
        motion/Motion1DPositionVelocityAccelDoubleTimed.h
        motion/QuarticRoots.cpp
        motion/QuarticRoots.h
)

target_link_libraries(main ${PNG_LIBRARY})

add_executable(main_rrtgraphtest
        RRTGraph.tpp
        RRTGraph.h
        main_rrtgraphtest.cpp
        statespace/2d/Map2DVis.cpp
        statespace/2d/Map2D.cpp
        statespace/2d/Map2D.h
        statespace/2d/State2D.cpp
        statespace/2d/State2D.h
        statespace/2d/State2DMathBase.h
        statespace/2d/State2DMathBase.tpp
        statespace/2d/State2DMath.cpp
        statespace/2d/State2DMath.h)

add_executable(main_modelracertest
        main_modelracertest.cpp
        statespace/racer/ModelRacer.cpp
        statespace/racer/ModelRacer.h
        statespace/racer/StateRacer.cpp
        statespace/racer/StateRacer.h
        )

target_link_libraries(main_rrtgraphtest ${PNG_LIBRARY})

# Unit tests.  Run from the repository root so the relative map paths resolve:
#   cmake --build build --target unit_tests && ./build/unit_tests
# An optional argument filters by suite or test name substring.
add_executable(unit_tests
        tests/test_framework.h
        tests/test_framework.cpp
        tests/toy_state_space.h
        tests/test_utils.cpp
        tests/test_rrtgraph.cpp
        tests/test_rrt_engine.cpp
        tests/test_2d.cpp
        tests/test_3d.cpp
        utils.cpp
        statespace/2d/State2D.cpp
        statespace/2d/State2DMath.cpp
        statespace/2d/State2DElevationMath.cpp
        statespace/2d/Map2D.cpp
        statespace/2d/Map2DVis.cpp
        statespace/3d/State3D.cpp
        statespace/3d/State3DMath.cpp
        statespace/3d/Map3D.cpp
        statespace/3d/Map3DVis.cpp
)
target_link_libraries(unit_tests ${PNG_LIBRARY})
