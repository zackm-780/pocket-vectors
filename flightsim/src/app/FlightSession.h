#pragma once
// What a flight leaves on the card while it is flown: its flight log entry (U2, app/FlightLog.h) and
// the resume files (U5, app/ResumeState.h). U1: it also scores the landings (app/LandingScore.h).
// The app calls it when a flight starts, once per frame and on quit, in every run; only interactive
// runs give it files to write.
//
// One flight is one row in the log, however many times it is resumed: a flight that can be resumed
// keeps its entry open (flightlog_open.csv) when the game quits. The entry is closed only when its
// resume.ini is gone: when another flight has started, or at the next start of the game when there
// is nothing left to resume.

#include <string>

#include "app/FlightLog.h"
#include "app/LandingScore.h"  // U1
#include "app/ResumeState.h"

namespace fsim {

class FlightSession {
public:
    // U1: an empty path: that file is not written.
    struct Files {
        std::string log, openLog;           // flightlog.csv, flightlog_open.csv
        std::string resumeIni, resumePlan;  // resume.ini, resume_plan.fms
    };
    FlightSession(const Simulation& sim, const NavDatabase& nav, const Files& files)
        : sim_(sim), nav_(nav), files_(files), resume_(files.resumeIni, files.resumePlan) {}

    // At the start of the game: records a flight the game did not close, unless resume.ini holds it
    // (also one that cannot be flown now, for example without its terrain pack).
    void recover();
    // Before Simulation::init(): from here on the simulation is not the flight before any more. When
    // init fails, that flight stays as it was last saved.
    void beforeStart() { starting_ = true; }
    // After Simulation::init(): a new entry, or the open one goes on. A new flight removes the
    // resume files of the one before and closes its entry.
    void started();
    // Once per frame, after the simulation step. Files are written every 60 s of flight, at a
    // touchdown and when the game is paused.
    void frame(bool paused, bool gpwsWarning);
    void quit();
    // U1: the flight's landing score, and its log entry so far.
    LandingScorer& landing() { return landing_; }
    const FlightLogEntry& entry() const { return recorder_.entry(); }

private:
    void recoverUnless(const std::string& startUtc);  // the open entry, when it is another flight
    FlightLogEntry entryNow() const;                  // with the arrival when it has landed
    void closeLog(FlightEnd why);
    void writeOpenLog(const std::string& outcome);
    void apply(ResumeTracker::Do what);

    const Simulation& sim_;
    const NavDatabase& nav_;
    Files files_;
    FlightRecorder recorder_;
    ResumeTracker tracker_;
    LandingScorer landing_;  // U1
    ResumeFile resume_;
    bool starting_ = false;      // between beforeStart() and started()
    bool resumeOnDisk_ = false;  // resume.ini holds this flight
    double lastSimS_ = 0;
};

}  // namespace fsim
