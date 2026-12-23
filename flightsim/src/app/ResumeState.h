#pragma once
// U5: resume where you left off. conf/resume.ini is the scenario the flight started from (so RESTART
// FLIGHT still works) plus a [resume] section: where the aircraft was and what it was doing.
// conf/resume_plan.fms (or resume_plan2.fms) is the flight plan at that moment.
//
//   ResumeState     the [resume] section. captureResume() fills it from a running simulation;
//                   Simulation::init() puts it back (start condition, controls, plan, autopilot).
//   ResumeTracker   pure: when to save. Every 60 s of flight, on pause and on quit, but only from a
//                   stable point (resumeStablePoint); after a crash or a finished flight there is
//                   nothing to resume.
//   ResumeFile      writes and removes the two files (app/FlightSession decides when).
//
// The plan. An .fms file names the procedures without their legs and forgets the present position, so
// the [resume] section also lists the legs (type:ident@altitude). Restoring loads the file, applies the
// procedures again and drops the legs that are not in the list (flown past or cut off by a
// Direct-To). Then the active leg is where it was. A list that no longer fits (another data pack)
// falls back to the active fix, then to HDG with CHECK FLIGHT PLAN.

#include <functional>
#include <string>
#include <vector>

#include "autopilot/Autopilot.h"
#include "core/AircraftProfile.h"
#include "core/AircraftState.h"
#include "core/AutopilotState.h"
#include "core/ControlInputs.h"
#include "core/NavTypes.h"
#include "nav/Navigator.h"
#include "sim/FlightModel.h"
#include "world/Atmosphere.h"

namespace fsim {

class Ini;
class NavDatabase;
class Simulation;
struct Scenario;

struct ResumeState {
    static constexpr int kVersion = 1;  // another version is refused

    bool onGround = false;
    double latDeg = 0, lonDeg = 0, altMslFt = 0;
    float headingTrueDeg = 0, iasKt = 0;
    float flightPathDeg = 0;  // through the air mass, + = climbing
    int flapDetent = 0;
    bool gearDown = true;
    float speedbrakeNorm = 0;
    bool speedbrakeArmed = false;
    std::vector<float> fuelTanksLbs;
    float throttleNorm = 0, mixtureNorm = 1;
    float elevTrimNorm = 0, aileronTrimNorm = 0, rudderTrimNorm = 0;
    double simTimeS = 0;    // simulated seconds since the start of the flight, all sessions
    world::UtcTime skyUtc;  // the time of day in the sky
    float altimeterSettingHpa = 1013.25f;

    // Flight plan. planPath: in the file a name next to resume.ini, a full path once loaded.
    std::string planPath;  // empty = no plan
    std::string originIdent, destIdent;
    float cruiseAltFt = 0, distToDestNm = 0;
    bool autoTransition = false;  // the approach transition was chosen by the navigator
    struct PlanLeg {
        LegType type = LegType::TF;
        std::string ident;  // spaces as '_'
        bool missedApproach = false;
        AltConstraint alt;  // an .fms file only has "at"
    };
    std::vector<PlanLeg> legs;
    int approachStartLeg = -1;  // in legs; -1: no approach
    LatLon legFix;              // the active leg's fix
    Navigator::Guidance guidance;

    AutopilotState ap;  // switches, modes and bugs only
    Autopilot::Targets apTargets;

    std::string logRow;  // the flight's row in the flight log so far (its start time included)
};

// ---- capture and text ---------------------------------------------------------------------------
// planText receives the .fms text (empty without a plan); planPath is left empty.
ResumeState captureResume(const Simulation& sim, const std::string& logRow, std::string& planText);
std::string resumeToIni(const ResumeState& r);  // the [resume] section
// Every key must be there and in range: a cut-off file or another version is an error.
bool parseResume(const Ini& ini, ResumeState& out, std::string& error);

// The time in the sky at sim time 0 of this simulation run.
world::UtcTime flightStartUtc(const Simulation& sim);

// ---- putting it back (Simulation::init) -------------------------------------------------------------
void applyResumeStart(const ResumeState& r, const AircraftProfile& profile, StartCondition& start);
void applyResumeControls(const ResumeState& r, const AircraftProfile& profile,
                         ControlInputs& pilot);
enum class ResumePlan {
    Restored,  // or there was none
    Changed,   // the active leg is there, other legs or the approach are not
    LegLost    // fly on in HDG
};
ResumePlan restoreResumePlan(const ResumeState& r, const NavDatabase& nav,
                             const std::string& navDir, const AircraftState& s,
                             Navigator& navigator);
// The autopilot as saved; with the leg lost, HDG on the present heading instead of NAV / LOC / G/S.
void restoreResumeAutopilot(const ResumeState& r, ResumePlan plan, const AircraftState& s,
                            const NavState& nav, Autopilot& autopilot);

// ---- when to save -----------------------------------------------------------------------------------
constexpr float kResumeMinAglFt = 300.0f;
constexpr float kResumeMaxBankDeg = 45.0f, kResumeMaxPitchDeg = 30.0f;
constexpr float kResumeStoppedKt = 1.0f;

// Airborne above 300 ft in a normal attitude, no stall and no GPWS warning, or stopped on the ground.
bool resumeStablePoint(const AircraftState& s, bool gpwsWarning);

class ResumeTracker {
public:
    enum class Do { Nothing, Save, Remove };
    static constexpr double kSaveEveryS = 60.0;  // sim time
    static constexpr double kFinishedS = 60.0;   // stopped this long after landing elsewhere
    static constexpr double kArrivalNm = 2.0;

    // departureIdent: the airport of a runway start, empty for a start in the air. flown: the flight
    // has been in the air (one that is resumed on the ground).
    void begin(const std::string& departureIdent, const AircraftState& s, bool flown);
    void stop() { active_ = false; }
    // Once per frame. dtS: sim time since the last call. The caller does what comes back.
    Do update(const AircraftState& s, double dtS, bool paused, bool gpwsWarning,
              const NavDatabase& nav);
    // On quit. Nothing: the last file stays.
    Do quit(const AircraftState& s) const;
    bool finished() const { return finished_; }

private:
    bool active_ = false;
    std::string departureIdent_;
    bool wasAirborne_ = false, finished_ = false, crashed_ = false;
    bool wasPaused_ = true, due_ = false, gpwsWarning_ = false;
    double sinceSaveS_ = 0, stoppedS_ = 0;
};

// ---- files --------------------------------------------------------------------------------------------
class ResumeFile {
public:
    ResumeFile(std::string iniPath, const std::string& planPath);
    // Writes the plan (only when it changed) and then the state, each with writeFileAtomic. A new
    // plan goes to the other one of two files (resume_plan.fms, resume_plan2.fms): until the new
    // state is there too, the last good save keeps its own plan.
    bool save(const Simulation& sim, const std::string& logRow);
    void remove();
    const std::string& path() const { return iniPath_; }

private:
    std::string iniPath_, planPaths_[2];
    int planInUse_ = -1;      // the one resume.ini names; -1: not looked up yet
    std::string planOnDisk_;  // what save() wrote last
};

// Loads resume.ini and checks that this installation can fly it: the aircraft, the airport and
// runway, and a position the terrain covers (`covered`, may be empty). False with the reason in
// `error`; the reason is empty when there is no file.
using TerrainCoversFn = std::function<bool(double latDeg, double lonDeg)>;
bool loadResume(const std::string& path, const NavDatabase& nav, const std::string& aircraftDir,
                const TerrainCoversFn& covered, Scenario& out, std::string& error);

// ---- the main menu ---------------------------------------------------------------------------------------
// "RESUME: C172P, 42 NM TO KOTH"; "..., NEAR KCVO" without a destination, "..., AT KCVO" when parked.
std::string resumeLabel(const Scenario& s, const NavDatabase& nav);
// "6500 FT  118 KT  1:12 FLOWN"
std::string resumeSummary(const Scenario& s);

}  // namespace fsim
