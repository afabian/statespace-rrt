#include "VisCamera.h"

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

void VisCamera::clipMatrix(float out[16], float window_w, float window_h) const {
    // Plot -> window pixels -> clip space, collapsed into one matrix.  Window pixels have y down
    // and clip space has y up, which is where the negative row comes from.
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
