#include "app/FlightSession.h"

#include <algorithm>
#include <cstdio>
#include <utility>
#include <vector>

#include "app/Scenario.h"
#include "app/Simulation.h"
#include "core/Log.h"
#include "core/Paths.h"

namespace fsim {
namespace {

// U6: why a challenge was not passed, for the log.
const char* failureWord(ChallengeOutcome o) {
    switch (o) {
    case ChallengeOutcome::Crashed: return "CRASHED";
    case ChallengeOutcome::OffRunway: return "OFF RUNWAY";
    case ChallengeOutcome::WrongAirport: return "WRONG AIRPORT";
    case ChallengeOutcome::WrongRunway: return "WRONG RUNWAY";
    case ChallengeOutcome::TooSlow: return "TOO SLOW";
    case ChallengeOutcome::InProgress:
    case ChallengeOutcome::Passed: break;
    }
    return "";
}

}  // namespace

FlightLogEntry FlightSession::entryNow() const {
    FlightLogEntry e = recorder_.entry();
    if (recorder_.hasTouchdown())
        fillArrival(e, recorder_.touchdownLatDeg(), recorder_.touchdownLonDeg(), nav_);
    if (landing_.last()) applyLanding(e, *landing_.last());  // U1
    return e;
}

void FlightSession::recover() {
    Scenario sc;
    std::string error;
    FlightLogEntry row;
    const bool saved = fileExists(files_.resumeIni) && loadScenario(files_.resumeIni, sc, error) &&
                       sc.resume && parseFlightLogRow(sc.resume->logRow, row);
    recoverUnless(saved ? row.startUtc : "");
}

void FlightSession::recoverUnless(const std::string& startUtc) {
    if (files_.openLog.empty() || files_.log.empty() || !fileExists(files_.openLog)) return;
    const std::vector<FlightLogEntry> open = readFlightLog(files_.openLog, 1);
    if (!startUtc.empty() && !open.empty() && open.front().startUtc == startUtc) return;
    if (recoverOpenFlight(files_.openLog, files_.log))
        LOG_INFO("flight log: recorded a flight the game did not close");
}

void FlightSession::closeLog(FlightEnd why) {
    if (!recorder_.active()) return;
    FlightLogEntry e = entryNow();
    e.outcome = recorder_.end(why).outcome;
    if (!files_.log.empty()) {
        if (appendFlightLog(files_.log, e))
            LOG_INFO("flight log: %s", flightLogRow(e).c_str());
        else
            LOG_WARN("flight log: cannot write %s", files_.log.c_str());
    }
    if (!files_.openLog.empty()) std::remove(files_.openLog.c_str());
}

void FlightSession::writeOpenLog(const std::string& outcome) {
    if (files_.openLog.empty()) return;
    FlightLogEntry e = entryNow();
    e.outcome = outcome;
    if (!writeOpenFlight(files_.openLog, e))
        LOG_WARN("flight log: cannot write %s", files_.openLog.c_str());
}

void FlightSession::started() {
    const AircraftState& s = sim_.aircraft();
    const ResumeState* r = sim_.resumedFrom();
    FlightLogEntry open;
    const bool goesOn = r && parseFlightLogRow(r->logRow, open);
    const std::string startUtc = goesOn ? open.startUtc : "";
    starting_ = false;
    // First the files, then the log: a power cut in between must not leave a flight in both.
    if (!r && !files_.resumeIni.empty()) resume_.remove();
    if (recorder_.active() && recorder_.entry().startUtc != startUtc)
        closeLog(FlightEnd::NewFlight);
    recoverUnless(startUtc);  // of an earlier session
    if (goesOn) {
        recorder_.resume(open, s);
        writeOpenLog("IN FLIGHT");
    } else {
        recorder_.begin(sim_.scenario(), sim_.profile().id, formatUtcNow(), s);
    }
    lastSimS_ = s.simTimeS;
    const Scenario& sc = sim_.scenario();
    tracker_.begin(sc.startKind == "runway" ? sc.airportIdent : "", s,
                   recorder_.entry().airborneS > 0);
    resumeOnDisk_ = r != nullptr && !files_.resumeIni.empty();
    landing_.begin(sim_.profile(), s);  // U1: after the old flight's entry is closed
    challenge_.stop();                  // U6
    if (!sc.challengeId.empty()) {
        Challenge c;
        if (findChallenge_ && findChallenge_(sc.challengeId, c))
            challenge_.begin(std::move(c));
        else
            LOG_WARN("challenge: '%s' not found, a normal flight", sc.challengeId.c_str());
    }
}

ChallengeDebrief FlightSession::finishChallenge() {
    ChallengeDebrief d{challenge_.challenge(), challenge_.judge(*landing_.last()), {}};
    if (d.result.outcome == ChallengeOutcome::InProgress) return d;
    d.news = recordChallenge(resultsPath_, d.challenge.id, d.result,
                             formatUtcNow().substr(0, 10));  // the date
    if (d.result.outcome == ChallengeOutcome::Passed)
        LOG_INFO("challenge: %s %s %d", d.challenge.id.c_str(), medalLabel(d.result.medal),
                 d.result.score);
    else
        LOG_INFO("challenge: %s %s", d.challenge.id.c_str(), failureWord(d.result.outcome));
    challenge_.stop();
    apply(ResumeTracker::Do::Remove);
    tracker_.stop();
    return d;
}

void FlightSession::apply(ResumeTracker::Do what) {
    if (what == ResumeTracker::Do::Remove) {
        if (!files_.resumeIni.empty()) resume_.remove();
        resumeOnDisk_ = false;
    } else if (what == ResumeTracker::Do::Save) {
        if (!files_.resumeIni.empty() && !files_.resumePlan.empty()) {
            FlightLogEntry e = entryNow();
            e.outcome = "IN FLIGHT";
            if (resume_.save(sim_, flightLogRow(e)))
                resumeOnDisk_ = true;
            else
                LOG_WARN("resume: cannot write %s", resume_.path().c_str());
        }
        writeOpenLog("IN FLIGHT");  // the two belong together: resumed, or recorded without it
        recorder_.checkpointDone();
    }
}

void FlightSession::frame(bool paused, bool gpwsWarning) {
    if (!recorder_.active() || starting_) return;
    const AircraftState& s = sim_.aircraft();
    const double dtS = std::max(0.0, s.simTimeS - lastSimS_);  // sim time: nothing while paused
    lastSimS_ = s.simTimeS;
    recorder_.update(s, dtS, dtS <= 0.0);
    if (landing_.update(s, dtS, nav_)) {  // U1
        const LandingScore& l = *landing_.last();
        char text[32];
        landingMessage(l, text, sizeof text);
        LOG_INFO("landing: %s  %s %s", text,
                 l.contact.onRunway ? l.contact.airportIdent.c_str() : "-",
                 l.contact.onRunway ? l.contact.runwayIdent.c_str() : "-");
        challenge_.onContact(l, recorder_.entry().flightS);  // U6: before a crash closes the log
    }
    apply(tracker_.update(s, dtS, paused, gpwsWarning, nav_));
    if (s.crashed) {
        closeLog(FlightEnd::Crash);
        return;
    }
    if (recorder_.checkpointDue()) {  // every 60 s of flight and at each touchdown
        writeOpenLog("IN FLIGHT");
        recorder_.checkpointDone();
    }
}

void FlightSession::quit() {
    if (!recorder_.active()) return;
    if (!starting_) apply(tracker_.quit(sim_.aircraft()));
    tracker_.stop();
    if (resumeOnDisk_) {
        writeOpenLog(kQuitOutcome + recorder_.end(FlightEnd::Quit).outcome);
    } else {
        closeLog(FlightEnd::Quit);
    }
}

}  // namespace fsim
