#ifndef VISCAMERA_H
#define VISCAMERA_H

// Maps between plot coordinates, which are whatever the state space exported, and the pixels of
// the view rectangle.  The view is the whole window minus the side panel, so it does not start at
// the window origin and the conversions have to account for that.
//
// Plot y grows downward by default, the same way most exported maps index their rows.  A state
// space whose own coordinates are +y up sets plot_y_up in the file, which sets flip_y here: the
// readout then still shows the state's own y rather than a negated one, which is the whole reason
// the flip lives in the camera rather than being folded into the exported coordinates.
class VisCamera {

public:
    // Plot units per pixel.  One number, not two, so circles stay circular and a zoom gesture
    // cannot shear the picture.
    double scale = 1;

    // Plot coordinate at the centre of the view.
    double center_x = 0;
    double center_y = 0;

    // Set from the file's plot_y_up key.  When true, larger plot y draws higher up the window.
    bool flip_y = false;

    // Current view rectangle in window pixels.
    float view_x = 0;
    float view_y = 0;
    float view_w = 1;
    float view_h = 1;

    void setView(float x, float y, float w, float h);

    void plotToScreen(double plot_x, double plot_y, float* screen_x, float* screen_y) const;
    void screenToPlot(float screen_x, float screen_y, double* plot_x, double* plot_y) const;

    // Frames the given plot rectangle with a margin, which is both the initial view and what the
    // fit command returns to.
    void fit(double x_min, double y_min, double x_max, double y_max, double margin_fraction);

    // Zooms about a screen point, keeping the plot coordinate under it fixed.  That is what makes
    // wheel zoom feel like it is pulling the map rather than recentring it.
    void zoomAt(float screen_x, float screen_y, double factor);

    void panPixels(float dx, float dy);

    // The plot rectangle currently visible, for culling and for the axis readout.
    void visiblePlotRect(double* x_min, double* y_min, double* x_max, double* y_max) const;

    // Column-major 4x4 that takes plot coordinates to clip space, for the vertex shaders.
    void clipMatrix(float out[16], float window_w, float window_h) const;

};

#endif
