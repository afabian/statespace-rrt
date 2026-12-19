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
        vis/VisExport.tpp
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
        status.cpp
        status.h
        Scenario.cpp
        Scenario.h
        RunReport.cpp
        RunReport.h
        Options.cpp
        Options.h
        vis/RRTVisFile.cpp
        vis/RRTVisFile.h
        vis/VisPng.cpp
        vis/VisPng.h
        vis/VisTraits.h
        vis/VisExport.h
        vis/VisExport.tpp
        statespace/2d/State2DVisTraits.h
        statespace/floater/StateFloaterVisTraits.h
        statespace/racer/StateRacerVisTraits.h
        statespace/2d/State2D.cpp
        statespace/2d/State2D.h
        statespace/2d/State2DMathBase.h
        statespace/2d/State2DMathBase.tpp
        statespace/2d/State2DMath.cpp
        statespace/2d/State2DMath.h
        statespace/2d/State2DElevationMath.cpp
        statespace/2d/State2DElevationMath.h
        statespace/2d/Map2D.cpp
        statespace/2d/Map2D.h
        statespace/3d/State3D.cpp
        statespace/3d/State3D.h
        statespace/3d/State3DMath.cpp
        statespace/3d/State3DMath.h
        statespace/3d/Map3DVis.cpp
        statespace/3d/Map3D.cpp
        statespace/3d/Map3D.h
        statespace/3d/Map3DRender.h
        statespace/floater/StateFloater.cpp
        statespace/floater/StateFloater.h
        statespace/floater/StateFloaterMath.cpp
        statespace/floater/StateFloaterMath.h
        statespace/floater/MapFloater.cpp
        statespace/floater/MapFloater.h
        statespace/racer/MapRacer.cpp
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

# rrtvis: the interactive viewer.  It links none of the planner, only the shared file format, so
# that a run stays viewable independently of the engine that produced it.  SDL2 and OpenGL are
# optional: without them the viewer is skipped and everything else still builds, because the
# planner itself needs neither.
find_package(SDL2 QUIET)
set(OpenGL_GL_PREFERENCE GLVND)
find_package(OpenGL QUIET)
if(SDL2_FOUND AND OPENGL_FOUND)
    add_executable(rrtvis
            vis/RRTVisFile.cpp
            vis/RRTVisFile.h
            vis/app/vis_main.cpp
            vis/app/VisApp.cpp
            vis/app/VisApp.h
            vis/app/VisCamera.cpp
            vis/app/VisCamera.h
            vis/app/VisCanvas.cpp
            vis/app/VisCanvas.h
            vis/app/VisGL.h
            vis/app/VisStateSpace.cpp
            vis/app/VisStateSpace.h
            vis/app/VisStateSpace2D.cpp
            vis/app/VisStateSpaceRacer.cpp
            vis/app/VisStateSpaceFloater.cpp
            vis/app/VisStateSpace3D.cpp
            third_party/imgui/imgui.cpp
            third_party/imgui/imgui_draw.cpp
            third_party/imgui/imgui_tables.cpp
            third_party/imgui/imgui_widgets.cpp
            third_party/imgui/backends/imgui_impl_sdl2.cpp
            third_party/imgui/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(rrtvis PRIVATE
            ${SDL2_INCLUDE_DIRS}
            third_party/imgui
            third_party/imgui/backends)
    target_link_libraries(rrtvis ${SDL2_LIBRARIES} OpenGL::GL)
else()
    message(STATUS "rrtvis skipped: SDL2 or OpenGL was not found")
endif()

add_executable(main_rrtgraphtest
        RRTGraph.tpp
        RRTGraph.h
        main_rrtgraphtest.cpp
        status.cpp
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
        tests/test_scenario.cpp
        utils.cpp
        status.cpp
        Scenario.cpp
        statespace/2d/State2D.cpp
        statespace/2d/State2DMath.cpp
        statespace/2d/State2DElevationMath.cpp
        statespace/2d/Map2D.cpp
        statespace/3d/State3D.cpp
        statespace/3d/State3DMath.cpp
        statespace/3d/Map3D.cpp
        statespace/3d/Map3DVis.cpp
)
target_link_libraries(unit_tests ${PNG_LIBRARY})
