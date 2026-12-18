#ifndef RRT_STATUS_H
#define RRT_STATUS_H

#include <functional>
#include <string>

// One line of progress on the terminal, rewritten in place about once a second.
//
// It is written to stderr, and only when stderr is a terminal.  stdout carries the figures
// tools/regression.py parses, and a progress line redirected into a file is noise rather than
// progress, so neither of those gets one.
//
// Two things keep it off the hot path.  Advancing is an atomic add plus one clock read, so it
// wants to be called thousands of times a second rather than millions.  The detail text comes from
// a callback that runs only on the redraws that actually happen, so a phase can report something
// expensive to compute without paying for it on every sample.

// Turns the line on for the rest of the process.  It stays off when stderr is not a terminal,
// whatever is passed here.
void status_enable(bool enabled);

// Names the run.  Shown at the left of the line for every phase that follows.
void status_begin(const std::string& scenario);

// Starts a phase.  total_units is how much work it has, or 0 when that is not known, in which case
// the line shows a bare count instead of a percentage.  Resets progress and the detail callback.
void status_phase(const std::string& operation, long total_units);

// Adds to the current phase's progress.  Safe to call from several threads at once.
void status_advance(long units);

// Supplies the text shown after the progress figures.  It runs on whichever thread happens to
// trigger a redraw, so it must only read state that is safe to read from any of them.
//
// It is dropped by the next status_phase and by status_finish, which is what keeps a provider
// that captured something from outliving it: a phase ends before whatever it was reporting on
// goes out of scope.
void status_detail(std::function<std::string()> provider);

// Erases the line but leaves the phase running, so the next advance draws it again.  Call it
// before printing anything of your own while a phase is live, or the message lands on the end of
// the status line instead of on a line of its own.
void status_clear();

// Erases the line and ends the phase, so ordinary output starts on a clean one.  Call it before
// printing results.
void status_finish();

#endif
