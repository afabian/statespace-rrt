//
// Created by afabian on 2/27/2024.
//

#include <cmath>
#include "ModelRacer.h"

ModelRacer::ModelRacer(float _gas_strength, float _brake_strength, float _steering_strength, float _steering_friction, float _air_strength, float _dt_internal) {
    gas_strength = _gas_strength;
    brake_strength = _brake_strength;
    steering_strength = _steering_strength;
    steering_friction = _steering_friction;
    air_strength = _air_strength;
    dt_internal = _dt_internal;
}

void ModelRacer::reset() {
    state.set(0, 0, 0, 0);
}

void ModelRacer::setInitialState(float vi) {
    state.v = vi;
}

void ModelRacer::setInitialState(StateRacer *_state) {
    state = *_state;
}

void ModelRacer::setControls(float _gas, float _brake, float _steering) {
    gas = _gas;
    brake = _brake;
    steering = _steering;
}

void ModelRacer::getState(StateRacer *_state) {
    _state->set(state);
}

// Integrates exactly dt, in steps of at most dt_internal, with the final step shortened to land on
// dt rather than overshooting or being dropped.
//
// The previous loop ran `for (float t = 0; t < dt; t += dt_internal)` and took dt_now as the
// difference between successive values of t, which meant the first pass integrated nothing (t and
// t_last were both 0) and the remainder stopped at the largest multiple of dt_internal below dt, so
// the tail was never integrated.  Its `if (t > dt) t = dt;` clamp, which was there to land exactly
// on dt, could never run because the loop condition had already excluded t > dt.  At the shipped
// dt = T_MAX/T_STEPS = 0.008 and dt_internal = 0.001 that lost one step in eight, so every
// trajectory in the lookup table described a car travelling about 12% less far than specified.
void ModelRacer::run(float dt) {
    int steps = 0;
    if (dt > 0 && dt_internal > 0) {
        steps = (int)ceilf(dt / dt_internal);
    }

    for (int step = 0; step < steps; step++) {
        float elapsed = step * dt_internal;
        float dt_now = (elapsed + dt_internal > dt) ? (dt - elapsed) : dt_internal;

        // steering
        state.h += steering * steering_strength / (state.v + 1) * dt_now;

        // gas
        state.v += gas * gas_strength / (state.v + 1) * dt_now;

        // brake
        state.v -= brake * brake_strength * dt_now;
        if (state.v < 0) state.v = 0;

        // air resistance
        state.v -= air_strength * state.v * state.v * dt_now;

        // steering friction
        state.v -= fabsf(steering) * steering_strength * steering_friction * state.v * dt_now;

        // position
        // 0 degrees is +y / up, 90 degrees is +x / right
        state.x += state.v * sin(state.h) * dt_now;
        state.y += state.v * cos(state.h) * dt_now;
    }
}
