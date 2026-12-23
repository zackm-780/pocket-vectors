#pragma once
// U1: the landing score. Pure: no IO, no GL, no logging.
//
//   LandingContact  what was measured at one contact of the wheels.
//   LandingScore    the points and grade for the hardest contact of one landing.
//   LandingScorer   fed once per frame; finds the landings, bounces and crashes. No allocation
//                   except at a contact.
// The numbers are in one table at the top of LandingScore.cpp.

#include <cstddef>
#include <string>

#include "core/AircraftProfile.h"
#include "core/AircraftState.h"

namespace fsim {

class NavDatabase;

enum class LandingPart { SinkRate, Centerline, TouchdownZone, Speed, BankCrab };
constexpr int kLandingPartCount = 5;

// The flight values are those of the last frame in the air, the position is that of the first frame
// on the wheels.
struct LandingContact {
    double latDeg = 0, lonDeg = 0;
    float sinkFpm = 0, iasKt = 0, vrefKt = 0;  // vrefKt for the weight
    float bankDeg = 0;                         // + = right wing low
    float crabDeg = 0;  // nose minus track, + = nose right of the track, -180..180
    bool jet = false;
    bool onRunway = false;  // the fields below only when true
    std::string airportIdent, runwayIdent;
    float distFt = 0;                // past the landing threshold; negative before it
    float offsetM = 0;               // from the centerline, + = right (seen when landing)
    float runwayFt = 0, widthM = 0;  // landing threshold to the far end; pavement width
};

struct LandingScore {
    LandingContact contact;  // the hardest one
    bool measured = false;   // false: a crash without a landing, contact means nothing
    bool bounced = false, crashed = false;
    int points[kLandingPartCount] = {};
    int total = 0;     // 0..100, the sum of points (capped off the runway)
    char grade = 'F';  // A B C D E, F = crash
};

LandingScore scoreLanding(const LandingContact& contact, bool bounced);
int landingMaxPoints(LandingPart part);
char landingGrade(int total);  // of a landing; a crash is F whatever the total
LandingPart worstLandingPart(const LandingScore& score);  // most points lost, first one on a tie

// The runway whose pavement holds the point, in the landing direction of the track; on crossing
// runways the one best aligned with it. Fills the runway fields of `out`; false (and onRunway
// false) when there is none.
bool findRunwayUnder(const NavDatabase& nav, double latDeg, double lonDeg, double trackTrueRad,
                     LandingContact& out);

// ---- screen text (upper case ASCII) -------------------------------------------------------------
// "B 84  -180 FPM  4 M LEFT", at most 31 characters (Message::text).
void landingMessage(const LandingScore& score, char* out, size_t n);
const char* landingPartLabel(LandingPart part);
std::string landingPartValue(const LandingScore& score, LandingPart part);
// A sentence for the worst part, at most 46 characters; empty after a crash.
std::string landingHint(const LandingScore& score);

class LandingScorer {
public:
    static constexpr double kStoppedS = 2.0, kAfterCrashS = 3.0;
    static constexpr float kStoppedKt = 1.0f;
    static constexpr double kNamedBounceS = 0.3;  // a shorter skip on the struts is not a bounce

    // A flight starts or goes on.
    void begin(const AircraftProfile& profile, const AircraftState& s);
    // Once per frame. dtS: flight time, 0 while paused. True when last() changed.
    bool update(const AircraftState& s, double dtS, const NavDatabase& nav);
    // nullptr before the first landing or crash.
    const LandingScore* last() const { return haveLast_ ? &last_ : nullptr; }
    // True once after each contact or crash that changed last().
    bool consumeNews() {
        const bool news = news_;
        news_ = false;
        return news;
    }
    // True once when it is time for the debrief: stopped after a landing, or a while after a crash.
    // frameDtS: real time flown, 0 while paused or in a menu.
    bool debriefDue(const AircraftState& s, double frameDtS);

private:
    void recordAir(const AircraftState& s);
    LandingContact contactAt(const AircraftState& s, const NavDatabase& nav) const;
    bool onContact(const AircraftState& s, const NavDatabase& nav);
    void onCrash(const AircraftState& s, const NavDatabase& nav, bool contactNow);

    float vrefKt_ = 0, refWeightLbs_ = 0;
    bool jet_ = false;

    double timeS_ = 0;  // flight time since begin()
    double liftoffS_ = 0;
    double contactS_ = -1e9;  // the present landing's previous contact
    bool wasOnGround_ = false;

    // The last frame in the air.
    bool haveAir_ = false;
    float airSinkFpm_ = 0, airIasKt_ = 0, airBankDeg_ = 0, airCrabDeg_ = 0, airWeightLbs_ = 0;
    float airTrackTrueRad_ = 0;

    LandingScore last_;
    bool haveLast_ = false, news_ = false;
    bool landed_ = false;  // a landing, and no takeoff since
    bool armed_ = false;   // the debrief of that landing is still to come
    double stoppedS_ = 0;
    bool crashed_ = false, crashDue_ = false;
    double sinceCrashS_ = 0;
};

}  // namespace fsim
