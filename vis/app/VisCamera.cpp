#include "VisCamera.h"

#include <cmath>
#include <cstring>

void VisCamera::setView(float x, float y, float w, float h) {
    view_x = x;
    view_y = y;
    view_w = w > 1 ? w : 1;
    view_h = h > 1 ? h : 1;
}

void VisCamera::plotToScreen(double plot_x, double plot_y, float* screen_x, float* screen_y) const {
    double sense = flip_y ? -1.0 : 1.0;
    *screen_x = (float)(view_x + view_w * 0.5 + (plot_x - center_x) / scale);
    *screen_y = (float)(view_y + view_h * 0.5 + sense * (plot_y - center_y) / scale);
}

void VisCamera::screenToPlot(float screen_x, float screen_y, double* plot_x, double* plot_y) const {
    double sense = flip_y ? -1.0 : 1.0;
    *plot_x = center_x + (screen_x - view_x - view_w * 0.5) * scale;
    *plot_y = center_y + sense * (screen_y - view_y - view_h * 0.5) * scale;
}

void VisCamera::fit(double x_min, double y_min, double x_max, double y_max, double margin_fraction) {
    double width = x_max - x_min;
    double height = y_max - y_min;
    if (!(width > 0)) width = 1;
    if (!(height > 0)) height = 1;

    double scale_x = width / view_w;
    double scale_y = height / view_h;
    scale = (scale_x > scale_y ? scale_x : scale_y) * (1.0 + margin_fraction);
    center_x = (x_min + x_max) * 0.5;
    center_y = (y_min + y_max) * 0.5;
}

void VisCamera::zoomAt(float screen_x, float screen_y, double factor) {
    double anchor_x = 0;
    double anchor_y = 0;
    screenToPlot(screen_x, screen_y, &anchor_x, &anchor_y);

    scale /= factor;
    // A hard floor and ceiling keep the transform out of the range where single-precision
    // positions stop resolving and where the whole plot collapses to one pixel.
    if (scale < 1e-6) scale = 1e-6;
    if (scale > 1e9) scale = 1e9;

    double after_x = 0;
    double after_y = 0;
    screenToPlot(screen_x, screen_y, &after_x, &after_y);
    center_x += anchor_x - after_x;
    center_y += anchor_y - after_y;
}

void VisCamera::panPixels(float dx, float dy) {
    center_x -= dx * scale;
    center_y -= (flip_y ? -dy : dy) * scale;
}

void VisCamera::visiblePlotRect(double* x_min, double* y_min, double* x_max, double* y_max) const {
    double corner_x = 0;
    double corner_y = 0;
    double far_x = 0;
    double far_y = 0;
    screenToPlot(view_x, view_y, &corner_x, &corner_y);
    screenToPlot(view_x + view_w, view_y + view_h, &far_x, &far_y);
    *x_min = corner_x < far_x ? corner_x : far_x;
    *x_max = corner_x < far_x ? far_x : corner_x;
    *y_min = corner_y < far_y ? corner_y : far_y;
    *y_max = corner_y < far_y ? far_y : corner_y;
}

namespace {

// Column-major 4x4 multiply, out = a * b, as OpenGL wants them.
void multiply(const double a[16], const double b[16], double out[16]) {
    for (int col = 0; col < 4; col++) {
        for (int row = 0; row < 4; row++) {
            double sum = 0;
            for (int k = 0; k < 4; k++) {
                sum += a[k * 4 + row] * b[col * 4 + k];
            }
            out[col * 4 + row] = sum;
        }
    }
}

}

void VisCamera::eyePosition(double* x, double* y, double* z) const {
    // Azimuth sweeps around the vertical axis from +y towards +x, elevation lifts off the x-y
    // plane.  Plot z is up, which is the convention 3D's own state uses.
    *x = target_x + distance * cos(elevation_rad) * sin(azimuth_rad);
    *y = target_y + distance * cos(elevation_rad) * cos(azimuth_rad);
    *z = target_z + distance * sin(elevation_rad);
}

void VisCamera::fitOrbit(double x_min, double y_min, double z_min,
                         double x_max, double y_max, double z_max, double margin_fraction) {
    target_x = (x_min + x_max) * 0.5;
    target_y = (y_min + y_max) * 0.5;
    target_z = (z_min + z_max) * 0.5;

    double span = sqrt((x_max - x_min) * (x_max - x_min)
                     + (y_max - y_min) * (y_max - y_min)
                     + (z_max - z_min) * (z_max - z_min));
    if (!(span > 0)) {
        span = 1;
    }
    // Far enough back that a sphere enclosing the scene fits the field of view.  Using the
    // diagonal as the distance directly, which is the obvious thing to write, frames it far too
    // tightly: at this angle the visible height at that range is smaller than the diagonal itself.
    double half_angle = FIELD_OF_VIEW_RAD * 0.5;
    distance = (span * 0.5) / sin(half_angle) * (1.0 + margin_fraction);
}

void VisCamera::orbitPixels(float dx, float dy) {
    const double RADIANS_PER_PIXEL = 0.008;
    azimuth_rad -= dx * RADIANS_PER_PIXEL;
    elevation_rad += dy * RADIANS_PER_PIXEL;

    // Stopping just short of the poles keeps the up vector from becoming parallel to the view
    // direction, which would make the orientation undefined and the view flip.
    const double LIMIT = 1.5533;
    if (elevation_rad > LIMIT) elevation_rad = LIMIT;
    if (elevation_rad < -LIMIT) elevation_rad = -LIMIT;
}

void VisCamera::dollyBy(double factor) {
    if (factor > 0) {
        distance /= factor;
        if (distance < 1e-4) distance = 1e-4;
        if (distance > 1e9) distance = 1e9;
    }
}

void VisCamera::project(double plot_x, double plot_y, double plot_z,
                        float window_w, float window_h,
                        float* screen_x, float* screen_y, bool* visible) const {
    float matrix[16];
    clipMatrix(matrix, window_w, window_h);

    double clip[4];
    for (int row = 0; row < 4; row++) {
        clip[row] = matrix[row] * plot_x + matrix[4 + row] * plot_y
                  + matrix[8 + row] * plot_z + matrix[12 + row];
    }

    *visible = clip[3] > 1e-9;
    if (*visible) {
        *screen_x = (float)((clip[0] / clip[3] * 0.5 + 0.5) * window_w);
        *screen_y = (float)((1.0 - (clip[1] / clip[3] * 0.5 + 0.5)) * window_h);
    }
    else {
        *screen_x = 0;
        *screen_y = 0;
    }
}

void VisCamera::clipMatrix(float out[16], float window_w, float window_h) const {
    if (!orbit) {
        // Plot -> window pixels -> clip space, collapsed into one matrix.  Window pixels have y
        // down and clip space has y up, which is where the negative row comes from.
        double pixels_per_unit = 1.0 / scale;
        double sense = flip_y ? -1.0 : 1.0;
        double offset_x = view_x + view_w * 0.5 - center_x * pixels_per_unit;
        double offset_y = view_y + view_h * 0.5 - sense * center_y * pixels_per_unit;

        double sx = 2.0 / (window_w > 1 ? window_w : 1);
        double sy = 2.0 / (window_h > 1 ? window_h : 1);

        memset(out, 0, sizeof(float) * 16);
        out[0] = (float)(pixels_per_unit * sx);
        out[5] = (float)(-sense * pixels_per_unit * sy);
        out[10] = 1.0f;
        out[12] = (float)(offset_x * sx - 1.0);
        out[13] = (float)(1.0 - offset_y * sy);
        out[15] = 1.0f;
    }
    else {
        double eye_x = 0;
        double eye_y = 0;
        double eye_z = 0;
        eyePosition(&eye_x, &eye_y, &eye_z);

        // Look from the eye at the target, with plot z up.
        double forward[3] = { target_x - eye_x, target_y - eye_y, target_z - eye_z };
        double length = sqrt(forward[0]*forward[0] + forward[1]*forward[1] + forward[2]*forward[2]);
        if (!(length > 0)) {
            length = 1;
        }
        for (int i = 0; i < 3; i++) forward[i] /= length;

        double up[3] = { 0, 0, 1 };
        double right[3] = { forward[1]*up[2] - forward[2]*up[1],
                            forward[2]*up[0] - forward[0]*up[2],
                            forward[0]*up[1] - forward[1]*up[0] };
        double right_length = sqrt(right[0]*right[0] + right[1]*right[1] + right[2]*right[2]);
        if (!(right_length > 0)) {
            right_length = 1;
        }
        for (int i = 0; i < 3; i++) right[i] /= right_length;

        double true_up[3] = { right[1]*forward[2] - right[2]*forward[1],
                              right[2]*forward[0] - right[0]*forward[2],
                              right[0]*forward[1] - right[1]*forward[0] };

        double view[16] = {
            right[0], true_up[0], -forward[0], 0,
            right[1], true_up[1], -forward[1], 0,
            right[2], true_up[2], -forward[2], 0,
            -(right[0]*eye_x + right[1]*eye_y + right[2]*eye_z),
            -(true_up[0]*eye_x + true_up[1]*eye_y + true_up[2]*eye_z),
            (forward[0]*eye_x + forward[1]*eye_y + forward[2]*eye_z),
            1
        };

        // The near plane scales with the distance so that a scene framed at any size keeps usable
        // depth precision; a fixed near plane at this range would z-fight.
        double aspect = (window_w > 1 && window_h > 1) ? (double)window_w / window_h : 1.0;
        double near_plane = distance * 0.01 + 1e-3;
        double far_plane = distance * 10.0 + 1.0;
        double f = 1.0 / tan(FIELD_OF_VIEW_RAD * 0.5);

        double projection[16] = {
            f / aspect, 0, 0, 0,
            0, f, 0, 0,
            0, 0, (far_plane + near_plane) / (near_plane - far_plane), -1,
            0, 0, (2 * far_plane * near_plane) / (near_plane - far_plane), 0
        };

        double combined[16];
        multiply(projection, view, combined);
        for (int i = 0; i < 16; i++) {
            out[i] = (float)combined[i];
        }
    }
}
