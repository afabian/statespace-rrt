// rrtvis: an interactive view of one planner run.
//
//   rrtvis <file.rrtvis>
//
// The file comes from main --vis-out.  Everything needed is inside it, including the map image, so
// the viewer links none of the planner and a run stays viewable after the maps or the code move on.

#include "VisApp.h"
#include "VisGL.h"

#include "../../third_party/imgui/imgui.h"
#include "../../third_party/imgui/backends/imgui_impl_sdl2.h"
#include "../../third_party/imgui/backends/imgui_impl_opengl3.h"

#include <SDL2/SDL.h>

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

const int WINDOW_WIDTH = 1500;
const int WINDOW_HEIGHT = 950;

void printUsage(const char* program) {
    std::cout
        << "usage: " << program << " <file.rrtvis>\n\n"
        << "  Produced by the planner's --vis-out option, for example:\n"
        << "    ./main racer --samples 200000 --no-output --vis-out out/racer.rrtvis\n";
}

}

int main(int argc, char* argv[]) {
    if (argc != 2 || argv[1][0] == '-') {
        printUsage(argv[0]);
        return argc == 2 ? 0 : 1;
    }

    VisApp app;
    std::string error = "";
    if (!app.load(argv[1], &error)) {
        std::cerr << "rrtvis: " << error << std::endl;
        return 1;
    }

    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        std::cerr << "rrtvis: SDL_Init failed: " << SDL_GetError() << std::endl;
        return 1;
    }

    // 3.2 core is the floor for the shaders and vertex arrays this uses, and is far below what any
    // machine that can run the planner provides.
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 0);

    std::string title = std::string("rrtvis - ") + argv[1];
    SDL_Window* window = SDL_CreateWindow(
        title.c_str(), SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        WINDOW_WIDTH, WINDOW_HEIGHT,
        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    if (window == nullptr) {
        std::cerr << "rrtvis: cannot create a window: " << SDL_GetError() << std::endl;
        SDL_Quit();
        return 1;
    }

    SDL_GLContext context = SDL_GL_CreateContext(window);
    if (context == nullptr) {
        std::cerr << "rrtvis: cannot create an OpenGL 3.2 context: " << SDL_GetError() << std::endl;
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    SDL_GL_MakeCurrent(window, context);
    SDL_GL_SetSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    // No imgui.ini: the layout is fixed by the code, so the only thing persisting it would buy is
    // a file written into whatever directory the viewer happened to be started from.
    ImGui::GetIO().IniFilename = nullptr;
    ImGui::StyleColorsDark();
    ImGui_ImplSDL2_InitForOpenGL(window, context);
    ImGui_ImplOpenGL3_Init("#version 150");

    // Which renderer actually came back, because a session that silently falls back to software
    // looks exactly like a viewer that is too slow for the run it was given.
    const GLubyte* renderer = glGetString(GL_RENDERER);
    std::cout << "rrtvis: OpenGL renderer: "
              << (renderer != nullptr ? (const char*)renderer : "unknown") << std::endl;

    if (!app.initGraphics(&error)) {
        std::cerr << "rrtvis: " << error << std::endl;
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL2_Shutdown();
        ImGui::DestroyContext();
        SDL_GL_DeleteContext(context);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    app.fitView();

    bool running = true;
    bool dragging = false;
    bool drag_moved = false;
    while (running && !app.wantsQuit()) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            ImGui_ImplSDL2_ProcessEvent(&event);

            // The panels own the pointer and the keyboard whenever they want them, so the plot
            // only sees what they did not take.  Without this, dragging a slider would also pan.
            bool ui_has_mouse = ImGui::GetIO().WantCaptureMouse;
            bool ui_has_keys = ImGui::GetIO().WantCaptureKeyboard;

            if (event.type == SDL_QUIT) {
                running = false;
            }
            else if (event.type == SDL_WINDOWEVENT
                  && event.window.event == SDL_WINDOWEVENT_CLOSE
                  && event.window.windowID == SDL_GetWindowID(window)) {
                running = false;
            }
            else if (event.type == SDL_MOUSEWHEEL && !ui_has_mouse) {
                int mouse_x = 0;
                int mouse_y = 0;
                SDL_GetMouseState(&mouse_x, &mouse_y);
                float ticks = event.wheel.preciseY != 0.0f
                            ? event.wheel.preciseY : (float)event.wheel.y;
                app.handleWheel((float)mouse_x, (float)mouse_y, ticks);
            }
            else if (event.type == SDL_MOUSEBUTTONDOWN && !ui_has_mouse) {
                if (event.button.button == SDL_BUTTON_LEFT
                 || event.button.button == SDL_BUTTON_MIDDLE) {
                    dragging = true;
                    drag_moved = false;
                }
            }
            else if (event.type == SDL_MOUSEBUTTONUP) {
                // A press and release without movement selects; one that moved was a pan, and
                // changing the selection at the end of it would be a surprise.
                if (dragging && !drag_moved && event.button.button == SDL_BUTTON_LEFT) {
                    app.handleClick((float)event.button.x, (float)event.button.y);
                }
                dragging = false;
            }
            else if (event.type == SDL_MOUSEMOTION) {
                if (dragging && !ui_has_mouse) {
                    app.handleDrag((float)event.motion.xrel, (float)event.motion.yrel);
                    if (abs(event.motion.xrel) + abs(event.motion.yrel) > 0) {
                        drag_moved = true;
                    }
                }
                app.setMousePosition((float)event.motion.x, (float)event.motion.y, !ui_has_mouse);
            }
            else if (event.type == SDL_KEYDOWN && !ui_has_keys) {
                app.handleKey(event.key.keysym.sym);
            }
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();
        app.buildUI();
        ImGui::Render();

        int drawable_w = 0;
        int drawable_h = 0;
        SDL_GL_GetDrawableSize(window, &drawable_w, &drawable_h);
        int logical_w = 0;
        int logical_h = 0;
        SDL_GetWindowSize(window, &logical_w, &logical_h);
        app.setPixelScale(logical_w > 0 ? (float)drawable_w / (float)logical_w : 1.0f);

        glViewport(0, 0, drawable_w, drawable_h);
        glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        app.render(drawable_w, drawable_h);

        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        SDL_GL_SwapWindow(window);
    }

    app.shutdownGraphics();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImGui::DestroyContext();
    SDL_GL_DeleteContext(context);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
