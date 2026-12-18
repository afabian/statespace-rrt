#ifndef VISGL_H
#define VISGL_H

// One place to get at OpenGL, so if this machine ever needs a different way of resolving the 2.0+
// entry points only this header changes.  GL_GLEXT_PROTOTYPES asks glext.h to declare them, which
// works because libGL exports them directly here; the alternative is a block of function-pointer
// typedefs fed from SDL_GL_GetProcAddress.
#define GL_GLEXT_PROTOTYPES 1
#include <SDL2/SDL_opengl.h>

#endif
