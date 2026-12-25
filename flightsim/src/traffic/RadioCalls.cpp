#include "traffic/RadioCalls.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/AirportOps.h"
#include "traffic/TowerWords.h"

namespace fsim::traffic {
namespace {

// The legs, as seen from the runway.
constexpr double kFinalRad = degToRad(15), kFinalSlope = 0.1, kFinalWideM = 60;
constexpr double kBaseRad = degToRad(35), kBaseOutM = 200;
constexpr double kDownwindRad = degToRad(20);
constexpr double kEntryRad = degToRad(135);  // off the runway's course, toward the centerline
constexpr double kPatternMinM = nmToM(0.3), kPatternMaxM = nmToM(3);

// The moments.
constexpr double kFarFinalNm = 8, kNearFinalNm = 3, kShortFinalNm = 0.4;
constexpr double kFarNoticeNm = 3.5;               // FinalFar is noticed beyond this ...
constexpr double kFarTowerNm = 1, kFarSelfNm = 2;  // ... and may still be said down to these
constexpr double kClearanceNm = 5;                 // also: broken off on short final
constexpr double kClimbingFpm = 200;               // faster up: not on its way in
constexpr double kAroundS = 10, kHeldS = 2;
constexpr double kWasCloseS = 20;  // a break-off this long after it was near in
constexpr float kMovingKt = 1, kEnteringKt = 30, kExitKt = 70;
constexpr double kEdgeM = 10;  // around the pavement
constexpr double kTowerLookS = 1;
constexpr std::uint32_t kAskTicks = 10;  // mayLand, for each slot
constexpr double kTurnedNm = 1;          // the way to fly over the distance left: another way

// In the approach with far more way booked than the leftNm of this one: the flow sent it another.
bool sentElsewhere(const AirportFlow& flow, const FlowAircraft& f, double leftNm) {
    if (f.phase != FlowPhase::Approach) return false;
    const BookEntry* e = flow.book(f.field).find(f.bookId);
    return !e || e->distNm > leftNm + kTurnedNm;
}

// The player, as others see it.
constexpr double kPlayerFinalNm = 8, kPlayerSlope = 0.18, kPlayerWideM = 100;

// What is said of each moment (RadioWatch::Moment, in its order) with a tower and without.
using K = RadioCallKind;
struct Words {
    std::optional<K> open, closed;
};
constexpr Words kWords[] = {
    {{}, K::EnteringPattern},
    {{}, K::Downwind},
    {{}, K::Base},
    {K::OnFinal, K::Final},
    {{}, K::Final},
    {K::ClearedToLand, {}},
    {K::ClearedForTakeoff, K::TakingRunway},
    {K::LineUpAndWait, {}},
    {K::GoAround, K::GoingAround},
    {K::ExitRunway, {}},
    {{}, K::ClearOfRunway},
};

// An aircraft as seen from its runway.
struct Where {
    double alongM = 0, rightM = 0;
    double offRad = 0;  // its track off the runway's course, + to the right
    int side = 0;       // of the centerline: -1 left, +1 right
};

Where locate(const FieldRunways& runways, int runway, const TrafficPose& p) {
    const RunwayPos at = runways.position(runway, p.latDeg, p.lonDeg);
    return {at.alongM, at.rightM, wrapPi(p.trackTrueRad - runways[runway].courseTrueRad),
            at.rightM < 0 ? -1 : 1};
}

// Where a final is flown, whatever the track.
bool overFinal(const Where& w) {
    return w.alongM < 0 && std::fabs(w.rightM) < kFinalSlope * -w.alongM + kFinalWideM;
}

bool finalLeg(const Where& w) {
    return overFinal(w) && std::fabs(w.offRad) < kFinalRad;
}
bool baseLeg(const Where& w) {
    return w.alongM < 0 && std::fabs(w.rightM) > kBaseOutM &&
           std::fabs(wrapPi(w.offRad + w.side * degToRad(90))) < kBaseRad;
}
bool patternWide(const Where& w) {
    return std::fabs(w.rightM) > kPatternMinM && std::fabs(w.rightM) < kPatternMaxM;
}
bool downwindLeg(const Where& w) {
    return patternWide(w) && std::fabs(wrapPi(w.offRad - kPi)) < kDownwindRad;
}
bool entryLeg(const Where& w) {
    return w.alongM > 0 && patternWide(w) &&
           std::fabs(wrapPi(w.offRad + w.side * kEntryRad)) < kDownwindRad;
}
double toGoNm(const Where& w) {
    return mToNm((baseLeg(w) ? std::fabs(w.rightM) : 0.0) - w.alongM);
}

bool onStrip(const RunwayEnd& r, double alongM, double rightM, double edgeM) {
    return alongM >= r.startM - edgeM && alongM <= r.endM + edgeM &&
           std::fabs(rightM) <= r.halfWidthM + edgeM;
}
// On the pavement of this runway or of one that conflicts with it.
bool playerOnPavement(const FieldRunways& runways, int runway, const PlayerView& player) {
    if (!player.onGround) return false;
    for (int i = 0; i < runways.count(); ++i) {
        const RunwayPos p = runways.position(i, player.latDeg, player.lonDeg);
        if (runways.conflict(runway, i) && onStrip(runways[i], p.alongM, p.rightM, kEdgeM))
            return true;
    }
    return false;
}
// What may be said of the player to one that uses this runway.
RadioPlayer whereIsPlayer(const RadioField& field, int runway, const PlayerView& player) {
    if (playerOnPavement(field.runways, runway, player)) return RadioPlayer::OnRunway;
    const PlayerSeen& s = field.player.seen();
    if (player.onGround || s.doing != PlayerDoing::Arriving ||
        !field.runways.conflict(runway, s.runway))
        return RadioPlayer::NotSaid;
    const RunwayPos p = field.runways.position(s.runway, player.latDeg, player.lonDeg);
    const double offRad = wrapPi(player.trackTrueRad - field.runways[s.runway].courseTrueRad);
    const bool there = p.alongM < 0 && -p.alongM <= nmToM(kPlayerFinalNm) &&
                       std::fabs(offRad) < kFinalRad &&
                       std::fabs(p.rightM) < kPlayerSlope * -p.alongM + kPlayerWideM;
    return there ? RadioPlayer::OnFinal : RadioPlayer::NotSaid;
}

// Only these say where the player is.
bool saysPlayer(RadioCallKind kind) {
    return kind == K::GoAround || kind == K::GoingAround || kind == K::LineUpAndWait ||
           kind == K::EnteringPattern || kind == K::Downwind || kind == K::Base || kind == K::Final;
}

// ---- the words ----------------------------------------------------------------------------------

// A row as it is written: what does not fit is cut off, and that is remembered.
struct Line {
    RadioText::Row row;
    int len = 0;
    bool fits = true;

    Line& add(const char* s) {
        for (; *s != 0; ++s) {
            if (len == kRadioRowChars) {
                fits = false;
                break;
            }
            row.text[len++] = *s;
        }
        return *this;
    }
    Line& add(int n) {
        char text[12];
        std::snprintf(text, sizeof text, "%d", n);
        return add(text);
    }
    // The part in the accent color.
    Line& station(const char* name, const char* after) {
        row.stationAt = len;
        add(name).add(after);
        row.stationLen = len - row.stationAt;
        return *this;
    }
};

void finalPart(Line& line, const RadioFacts& f) {
    if (f.ils)
        line.add("ILS ");
    else if (f.miles > 0)
        line.add(f.miles).add(" MILE FINAL ");
    else
        line.add("FINAL ");
    line.add(f.runway);
}

void playerPart(Line& line, const RadioFacts& f) {
    if (f.player == RadioPlayer::NotSaid) return;
    line.add(", ").add(f.playerType);
    line.add(f.player == RadioPlayer::OnFinal ? " ON FINAL" : " ON RUNWAY");
}

void windPart(Line& line, const RadioFacts& f) {
    if (f.windKt == 0) {
        line.add(", WIND CALM");
        return;
    }
    char text[24];
    std::snprintf(text, sizeof text, ", WIND %03d/%d", f.windFromMagDeg, f.windKt);
    line.add(text);
}

// What the tower's row may do without when it does not fit.
struct Form {
    int speaker;  // 2: "NORTH BEND TOWER: ", 1: "TOWER: ", 0: none
    bool extra;   // the wind and where the player is
    bool runway;  // the read back has it too
    bool number;  // the last to go
};
constexpr Form kForms[] = {{2, true, true, true},   {1, true, true, true},   {0, true, true, true},
                           {0, true, false, true},  {1, false, true, true},  {0, false, true, true},
                           {0, false, false, true}, {0, false, false, false}};

Line instruction(const RadioFacts& f, const Form& form) {
    Line line;
    if (form.speaker == 2) line.station(f.station, " TOWER").add(": ");
    if (form.speaker == 1) line.station("TOWER", "").add(": ");
    line.add(f.callSign);
    const auto runway = [&] {
        if (form.runway) line.add(f.runway).add(" ");
    };
    switch (f.kind) {
    case RadioCallKind::ClearedToLand:
        if (form.number && f.number >= 2) line.add(", NUMBER ").add(f.number);
        line.add(", ");
        runway();
        line.add(f.option ? "CLEARED FOR THE OPTION" : "CLEARED TO LAND");
        if (form.extra) windPart(line, f);
        break;
    case RadioCallKind::LineUpAndWait:
        line.add(", ");
        runway();
        line.add("LINE UP AND WAIT");
        if (form.extra) playerPart(line, f);
        break;
    case RadioCallKind::ClearedForTakeoff:
        line.add(", ");
        runway();
        line.add("CLEARED FOR TAKEOFF");
        break;
    case RadioCallKind::GoAround:
        line.add(", GO AROUND");
        if (form.extra) playerPart(line, f);
        break;
    default:  // ExitRunway
        line.add(", EXIT ");
        runway();
        line.add("WHEN ABLE");
    }
    return line;
}

Line readBack(const RadioFacts& f) {
    const char* words = "EXITING ";  // ExitRunway
    if (f.kind == RadioCallKind::ClearedToLand)
        words = f.option ? "CLEARED OPTION " : "CLEARED TO LAND ";
    if (f.kind == RadioCallKind::LineUpAndWait) words = "LINE UP AND WAIT ";
    if (f.kind == RadioCallKind::ClearedForTakeoff) words = "CLEARED FOR TAKEOFF ";
    Line line;
    line.row.readBack = true;
    if (f.kind == RadioCallKind::GoAround)
        line.add("GOING AROUND");
    else
        line.add(words).add(f.runway);
    line.add(", ").add(f.callSign);
    return line;
}

void towerText(const RadioFacts& f, RadioText& out) {
    for (const Form& form : kForms) {
        const Line line = instruction(f, form);
        out.rows[0] = line.row;
        if (line.fits) break;
    }
    out.rows[1] = readBack(f).row;
}

// The pilot to an open tower: one row when it fits.
void reportText(const RadioFacts& f, RadioText& out) {
    Line who;
    who.station(f.station, " TOWER").add(", ").add(f.callSign);
    Line all = who;
    all.add(", ");
    finalPart(all, f);
    if (all.fits) {
        out.rows[0] = all.row;
        return;
    }
    Line rest;
    finalPart(rest, f);
    out.rows[0] = who.row;
    out.rows[1] = rest.row;
}

// No tower: the pilot says to the field what it is doing.
void selfText(const RadioFacts& f, RadioText& out) {
    Line who;
    who.station(f.station, " TRAFFIC").add(", ").add(f.callSign);
    out.rows[0] = who.row;

    Line what;
    const char* side = f.side > 0 ? "RIGHT " : "LEFT ";
    switch (f.kind) {
    case RadioCallKind::EnteringPattern:
        what.add("ENTERING ").add(side).add("DOWNWIND ").add(f.runway);
        break;
    case RadioCallKind::Downwind: what.add(side).add("DOWNWIND ").add(f.runway); break;
    case RadioCallKind::Base: what.add(side).add("BASE ").add(f.runway); break;
    case RadioCallKind::ClearOfRunway: what.add("CLEAR OF ").add(f.runway); break;
    case RadioCallKind::TakingRunway: what.add("TAKING RUNWAY ").add(f.runway); break;
    case RadioCallKind::GoingAround: what.add("GOING AROUND ").add(f.runway); break;
    default: finalPart(what, f);  // Final
    }
    Line line = what;
    playerPart(line, f);
    line.add(", ").station(f.station, "");
    if (!line.fits) {
        line = what;
        line.add(", ").station(f.station, "");
    }
    out.rows[1] = line.row;
}

bool separator(char c) {
    return c == ' ' || c == '-' || c == '/';
}
char upper(char c) {
    return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
}
char lower(char c) {
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
}

}  // namespace

const char* radioChatterName(RadioChatter c) {
    return c == RadioChatter::Full ? "full" : c == RadioChatter::Key ? "key" : "off";
}

bool parseRadioChatter(std::string_view text, RadioChatter& out) {
    for (RadioChatter c : {RadioChatter::Full, RadioChatter::Key, RadioChatter::Off}) {
        if (text == radioChatterName(c)) {
            out = c;
            return true;
        }
    }
    return false;
}

const char* radioCallKindName(RadioCallKind kind) {
    static constexpr const char* kNames[] = {"on final",
                                             "cleared to land",
                                             "line up and wait",
                                             "cleared for takeoff",
                                             "go around",
                                             "exit runway",
                                             "entering pattern",
                                             "downwind",
                                             "base",
                                             "final",
                                             "clear of runway",
                                             "taking runway",
                                             "going around",
                                             "player inbound",
                                             "player ready",
                                             "player going around",
                                             "player say again",
                                             "player leaving",
                                             "tower in use",
                                             "tower continue",
                                             "tower number",
                                             "tower land",
                                             "tower takeoff",
                                             "tower hold",
                                             "tower go around",
                                             "tower pattern",
                                             "tower roger",
                                             "tower unable"};
    static_assert(sizeof kNames / sizeof kNames[0] == kRadioCallKinds);
    return kNames[static_cast<int>(kind)];
}

int RadioText::chars() const {
    std::size_t n = 0;
    for (const Row& r : rows) n += std::strlen(r.text);
    return static_cast<int>(n);
}

void radioText(const RadioFacts& facts, RadioText& out) {
    out = RadioText{};
    if (playerSays(facts.kind) || towerToPlayer(facts.kind))
        towerRadioText(facts, out);
    else if (facts.kind == RadioCallKind::OnFinal)
        reportText(facts, out);
    else if (withTower(facts.kind))
        towerText(facts, out);
    else
        selfText(facts, out);
}

void radioStationName(std::string_view name, char (&out)[kRadioNameLen]) {
    constexpr std::size_t kMax = kRadioNameLen - 1;
    std::size_t n = 0, end = name.size();
    out[0] = 0;
    // Words from the back, for as long as the next one fits.
    for (;;) {
        while (end > 0 && separator(name[end - 1])) --end;
        if (end == 0) return;
        std::size_t from = end;
        while (from > 0 && !separator(name[from - 1])) --from;
        std::size_t len = end - from;
        const std::size_t need = len + (n > 0 ? 1 : 0);
        if (n + need > kMax) {
            if (n > 0) return;
            len = kMax;  // the last word alone is too long
        }
        const std::size_t shift = n > 0 ? len + 1 : len;
        std::memmove(out + shift, out, n + 1);
        for (std::size_t i = 0; i < len; ++i) out[i] = upper(name[from + i]);
        if (n > 0) out[len] = ' ';
        n += shift;
        end = from;
    }
}

void radioTypeName(std::string_view profileId, char (&out)[kRadioTypeLen]) {
    static constexpr struct {
        std::string_view id;
        const char* name;
    } kNames[] = {{"c172p", "SKYHAWK"},    {"pa28", "CHEROKEE"},     {"c182", "SKYLANE"},
                  {"c310", "TWIN CESSNA"}, {"global5000", "GLOBAL"}, {"737", "BOEING 737"},
                  {"787-8", "BOEING 787"}, {"a320", "AIRBUS"},       {"md11", "MD-11"},
                  {"b747", "BOEING 747"}};
    for (const auto& known : kNames) {
        if (std::equal(profileId.begin(), profileId.end(), known.id.begin(), known.id.end(),
                       [](char a, char b) { return lower(a) == b; })) {
            std::snprintf(out, kRadioTypeLen, "%s", known.name);
            return;
        }
    }
    const std::size_t n = std::min<std::size_t>(profileId.size(), kRadioTypeLen - 1);
    for (std::size_t i = 0; i < n; ++i) out[i] = upper(profileId[i]);
    out[n] = 0;
}

void radioWind(const TrafficWind& wind, float magVarDeg, int& fromMagDeg, int& kt) {
    fromMagDeg = kt = 0;
    if (wind.kt < 0.5f) return;
    kt = static_cast<int>(std::lround(wind.kt));
    fromMagDeg = static_cast<int>(std::lround(wrap360(wind.fromTrueDeg - magVarDeg) / 10.0)) * 10;
    if (fromMagDeg == 0) fromMagDeg = 360;
}

// ---- the watch ----------------------------------------------------------------------------------

void RadioWatch::configure(const RadioConditions& conditions) {
    surface_ = conditions.surface;
    startUtc_ = conditions.startUtc;
    nav_ = conditions.nav;
    radioTypeName(conditions.playerProfileId, playerType_);
    forget();
}

void RadioWatch::forget() {
    fields_ = {};
    tracks_ = {};
    towerS_ = -1e9;
}

void RadioWatch::lookAtFields(const RadioScene& scene) {
    const bool look = scene.simTimeS - towerS_ >= kTowerLookS - 1e-6;
    if (look) towerS_ = scene.simTimeS;
    for (int i = 0; i < kMaxFlowFields; ++i) {
        RadioField& f = fields_[static_cast<std::size_t>(i)];
        const Airport* airport = scene.flow.field(i).airport;
        const bool taken = airport != f.airport;
        if (taken) {
            f = RadioField{};
            f.airport = airport;
            if (airport) {
                radioStationName(radioName(*airport), f.name);
                if (nav_) f.magVarDeg = nav_->magVarDeg(airport->latDeg, airport->lonDeg);
                f.runways.build(*airport);
            }
        }
        if (!airport) continue;
        if (taken || look) {
            f.towerOpen = hasTower(*airport);
            if (startUtc_) {
                world::UtcTime t = *startUtc_;
                t.minute += static_cast<int>(scene.simTimeS / 60);
                t.second += std::fmod(scene.simTimeS, 60.0);
                f.towerOpen = towerOpen(*airport, t);
            }
        }
        f.player.update(f.runways, scene.player, scene.simTimeS);
    }
}

std::optional<RadioCallKind> RadioWatch::kindOf(Moment m, bool towerOpen) {
    static_assert(sizeof kWords / sizeof kWords[0] == kMoments);
    const Words& words = kWords[static_cast<int>(m)];
    return towerOpen ? words.open : words.closed;
}

RadioWatch::Moment RadioWatch::momentOf(RadioCallKind kind) {
    int m = 0;
    while (kWords[m].open != kind && kWords[m].closed != kind) ++m;
    return static_cast<Moment>(m);
}

bool RadioWatch::holds(Moment m, int slot, const RadioScene& scene, bool shown) const {
    const std::size_t i = static_cast<std::size_t>(slot);
    const FlowAircraft& f = scene.flow.aircraft(slot);
    const TrafficAircraft& a = scene.traffic.aircraft()[i];
    const TrafficPose& p = a.cur;
    const Track& t = tracks_[i];
    const RadioField& field = fields_[static_cast<std::size_t>(f.field)];
    const RunwayEnd& r = field.runways[f.runway];
    const Where w = locate(field.runways, f.runway, p);
    const bool flying = f.phase == FlowPhase::Approach && !p.onGround;
    const bool around = t.aroundS >= 0 && scene.simTimeS - t.aroundS <= kAroundS;
    const bool onCourse = flying && !around && !turnedAway(slot, scene);
    const bool inbound = onCourse && p.vsFpm <= kClimbingFpm;
    const bool straight = a.state == TrafficState::Arrival;
    const double nm = toGoNm(w), centreM = std::fabs(w.rightM);
    switch (m) {
    case Moment::Entering: return flying && entryLeg(w) && !(t.seen & bit(Moment::Downwind));
    case Moment::Downwind: return flying && downwindLeg(w);
    case Moment::Base: return onCourse && baseLeg(w);
    case Moment::FinalFar: {
        const double fromNm = field.towerOpen ? kFarTowerNm : kFarSelfNm;
        return inbound && straight && finalLeg(w) && nm <= kFarFinalNm &&
               (shown ? nm >= fromNm : nm > kFarNoticeNm);
    }
    case Moment::FinalNear:
        return inbound && finalLeg(w) && nm >= kShortFinalNm && (!straight || nm <= kNearFinalNm);
    case Moment::Clearance:  // the book is asked apart
        return inbound && (finalLeg(w) || baseLeg(w)) && nm >= kShortFinalNm &&
               nm <= kClearanceNm && !playerOnPavement(field.runways, f.runway, scene.player) &&
               !scene.traffic.givingWay(slot) && !finalNotLeft(slot, scene);
    case Moment::LineUp: {
        // Not a touch and go (its state is not Departure), nor a takeoff given up (it slows).
        const bool starting = f.phase == FlowPhase::Rolling && a.state == TrafficState::Departure &&
                              p.onGround && p.gsKt < kEnteringKt && p.gsKt >= a.prev.gsKt;
        return (f.phase == FlowPhase::LiningUp || starting) && p.gsKt >= kMovingKt &&
               !playerOnPavement(field.runways, f.runway, scene.player);
    }
    case Moment::Held:
        return f.phase == FlowPhase::LiningUp && centreM < r.halfWidthM + kEdgeM &&
               t.heldS >= kHeldS - 1e-6;
    case Moment::Around:
        return around && !p.onGround &&
               (f.phase == FlowPhase::Approach || f.phase == FlowPhase::Outbound);
    case Moment::Exit:
        return p.onGround && onStrip(r, w.alongM, w.rightM, 0) &&
               (f.phase == FlowPhase::Vacating ||
                (f.phase == FlowPhase::Landing && f.laps == 0 && p.gsKt < kExitKt));
    case Moment::Clear:
        return p.onGround && centreM > r.halfWidthM + kEdgeM &&
               (f.phase == FlowPhase::TaxiingIn || f.phase == FlowPhase::Stopped ||
                (f.phase == FlowPhase::Vacating && f.bookId == 0));
    default: return false;
    }
}

bool RadioWatch::mayLand(int slot, const RadioScene& scene) {
    const FlowAircraft& f = scene.flow.aircraft(slot);
    return f.bookId != 0 && scene.flow.book(f.field).mayLand(f.bookId, scene.simTimeS).yes;
}

bool RadioWatch::askLand(int slot, const RadioScene& scene) {
    Track& t = tracks_[static_cast<std::size_t>(slot)];
    if (t.askedTick == 0 || (ticks_ + static_cast<std::uint32_t>(slot)) % kAskTicks == 0) {
        t.landYes = mayLand(slot, scene);
        t.askedTick = ticks_;
    }
    return t.landYes && ticks_ - t.askedTick < kAskTicks;
}

// A new way round keeps the phase until it is flown to its end, and for some seconds the old
// line. The book has the way still to fly, which is then far more than is left of this approach.
bool RadioWatch::turnedAway(int slot, const RadioScene& scene) const {
    const FlowAircraft& f = scene.flow.aircraft(slot);
    if (f.id == 0 || f.phase != FlowPhase::Approach) return false;
    const Where w = locate(fields_[static_cast<std::size_t>(f.field)].runways, f.runway,
                           scene.traffic.aircraft()[static_cast<std::size_t>(slot)].cur);
    return (finalLeg(w) || baseLeg(w)) && sentElsewhere(scene.flow, f, toGoNm(w));
}

bool RadioWatch::finalNotLeft(int slot, const RadioScene& scene) const {
    const FlowAircraft& f = scene.flow.aircraft(slot);
    const FieldRunways& runways = fields_[static_cast<std::size_t>(f.field)].runways;
    const auto where = [&](int i) {
        return locate(runways, scene.flow.aircraft(i).runway,
                      scene.traffic.aircraft()[static_cast<std::size_t>(i)].cur);
    };
    const double nm = toGoNm(where(slot));
    for (int i = 0; i < kMaxTraffic; ++i) {
        const FlowAircraft& o = scene.flow.aircraft(i);
        if (i == slot || o.id == 0 || o.field != f.field || !runways.conflict(f.runway, o.runway))
            continue;
        const Where w = where(i);
        // Until it is off the line: it turns well before that.
        if (overFinal(w) && toGoNm(w) < nm &&
            (o.phase == FlowPhase::Outbound || sentElsewhere(scene.flow, o, toGoNm(w))))
            return true;
    }
    return false;
}

// What has happened to the aircraft since the last tick.
void RadioWatch::follow(int slot, const RadioScene& scene, bool fresh) {
    const std::size_t i = static_cast<std::size_t>(slot);
    const FlowAircraft& f = scene.flow.aircraft(slot);
    const TrafficPose& p = scene.traffic.aircraft()[i].cur;
    Track& t = tracks_[i];
    const bool wentAround = f.goArounds > t.goArounds;
    const bool again =
        f.phase != t.phase && (f.phase == FlowPhase::Approach || f.phase == FlowPhase::LiningUp);
    // Sent another way high up, it is not counted as going around: it stays in Approach and is
    // turned away, or climbs out. Near in that is a break-off; either way what it does next is new.
    const bool turned = turnedAway(slot, scene);
    const bool left = t.phase == FlowPhase::Approach && f.phase == FlowPhase::Outbound;
    const bool heard = t.aroundS >= 0 && scene.simTimeS - t.aroundS <= kAroundS;  // of it already
    const bool newWay = !heard && (left || (turned && !t.turned));
    const Where w = locate(fields_[static_cast<std::size_t>(f.field)].runways, f.runway, p);
    const bool nearIn = finalLeg(w) || baseLeg(w);
    const bool close = nearIn && toGoNm(w) <= kClearanceNm;
    // Not by where it points now: giving way may have turned it off both legs before the flow
    // sends it away.
    const bool wasIn = (t.told & bit(Moment::Clearance)) != 0 || close ||
                       (t.closeS >= 0 && scene.simTimeS - t.closeS <= kWasCloseS);
    const bool brokeOff = newWay && wasIn;
    if (wentAround || again || newWay) {
        t.seen = t.told = 0;
        t.aroundS = t.closeS = -1;
    } else if (f.phase == FlowPhase::Approach && close && !turned && !heard) {
        t.closeS = scene.simTimeS;
    }
    if (wentAround || brokeOff) t.aroundS = scene.simTimeS;
    // Kept until base or final again: a side-step that runs beside the old line is not another.
    if (nearIn) t.turned = turned;
    t.phase = f.phase;
    t.goArounds = f.goArounds;

    if (f.phase != FlowPhase::LiningUp || p.gsKt >= kMovingKt)
        t.heldS = 0;
    else  // one found standing there has stood long enough
        t.heldS = fresh ? kHeldS : t.heldS + kTrafficTickS;
    // It goes on after a wait that was told of: it may be sent once more.
    if ((t.told & bit(Moment::Held)) && p.gsKt >= kMovingKt) {
        t.seen = static_cast<std::uint16_t>(t.seen & ~bit(Moment::LineUp));
        t.told = static_cast<std::uint16_t>(t.told & ~bit(Moment::Held));
    }
}

int RadioWatch::update(const RadioScene& scene, Calls& out) {
    ++ticks_;
    lookAtFields(scene);
    int n = 0;
    for (int slot = 0; slot < kMaxTraffic; ++slot) {
        const FlowAircraft& f = scene.flow.aircraft(slot);
        Track& t = tracks_[static_cast<std::size_t>(slot)];
        if (f.id == 0) {
            t = Track{};
            continue;
        }
        const RadioField& field = fields_[static_cast<std::size_t>(f.field)];
        const bool fresh = t.id != f.id || t.airport != field.airport;
        if (fresh) {
            t = Track{};
            t.id = f.id;
            t.airport = field.airport;
            t.phase = f.phase;
            t.goArounds = f.goArounds;
        }
        follow(slot, scene, fresh);

        int latest = -1;
        for (int k = 0; k < kMoments; ++k) {
            const Moment m = static_cast<Moment>(k);
            if ((t.seen & bit(m)) || !holds(m, slot, scene, false)) continue;
            // A clearance is the tower's own act: one found on final has not had it yet.
            if (m == Moment::Clearance && (fresh || !(field.towerOpen && askLand(slot, scene))))
                continue;
            t.seen = static_cast<std::uint16_t>(t.seen | bit(m));
            latest = k;
        }
        if (fresh || latest < 0) continue;  // what was so already is no news
        const Moment m = static_cast<Moment>(latest);
        // Once the approach is further on, what came before is not said.
        const int approach = 2 * bit(Moment::Clearance) - 1;
        if (m <= Moment::Clearance && (t.seen & approach & ~(2 * bit(m) - 1))) continue;
        if (m == Moment::Held && (t.told & bit(Moment::LineUp))) continue;
        const std::optional<RadioCallKind> kind = kindOf(m, field.towerOpen);
        if (!kind) continue;
        out[static_cast<std::size_t>(n++)] = {++lastSerial_, *kind,    f.id,          f.field,
                                              field.airport, f.runway, scene.simTimeS};
    }
    return n;
}

bool RadioWatch::stillTrue(const RadioCall& call, const RadioScene& scene) const {
    const int slot = scene.traffic.slotOf(call.aircraftId);
    if (slot < 0 || tracks_[static_cast<std::size_t>(slot)].id != call.aircraftId) return false;
    const FlowAircraft& f = scene.flow.aircraft(slot);
    if (f.id != call.aircraftId || f.field != call.field || f.runway != call.runway) return false;
    const RadioField& field = fields_[static_cast<std::size_t>(call.field)];
    if (field.airport != call.airport || scene.flow.field(call.field).airport != call.airport ||
        withTower(call.kind) != field.towerOpen)
        return false;
    switch (call.kind) {
    case RadioCallKind::Final:
        return holds(Moment::FinalFar, slot, scene, true) ||
               holds(Moment::FinalNear, slot, scene, true);
    case RadioCallKind::ClearedToLand:
        return holds(Moment::Clearance, slot, scene, true) && mayLand(slot, scene);
    default: return holds(momentOf(call.kind), slot, scene, true);
    }
}

void RadioWatch::facts(const RadioCall& call, const RadioScene& scene, RadioFacts& out) const {
    const int slot = scene.traffic.slotOf(call.aircraftId);
    const FlowAircraft& f = scene.flow.aircraft(slot);
    const TrafficAircraft& a = scene.traffic.aircraft()[static_cast<std::size_t>(slot)];
    const RadioField& field = fields_[static_cast<std::size_t>(call.field)];
    const Runway& runway = call.airport->runways[static_cast<std::size_t>(call.runway)];
    const Where w = locate(field.runways, call.runway, a.cur);

    out = RadioFacts{};
    out.kind = call.kind;
    std::snprintf(out.station, sizeof out.station, "%s", field.name);
    std::snprintf(out.callSign, sizeof out.callSign, "%s", a.callSign);
    std::snprintf(out.runway, sizeof out.runway, "%s", runway.ident.c_str());
    out.side = w.side;
    if (call.kind == RadioCallKind::OnFinal || call.kind == RadioCallKind::Final) {
        const int miles = static_cast<int>(std::lround(toGoNm(w)));
        out.miles = miles >= 2 ? miles : 0;
    }
    out.ils = call.kind == RadioCallKind::OnFinal && scene.traffic.type(a.typeIndex).jet() &&
              runway.ils && !runway.ils->synthesized;
    if (call.kind == RadioCallKind::ClearedToLand) {
        out.number = scene.flow.book(call.field).number(f.bookId);
        out.option = f.laps > 0;
        radioWind(surface_, field.magVarDeg, out.windFromMagDeg, out.windKt);
    }
    if (saysPlayer(call.kind)) out.player = whereIsPlayer(field, call.runway, scene.player);
    if (out.player != RadioPlayer::NotSaid)
        std::snprintf(out.playerType, sizeof out.playerType, "%s", playerType_);
}

void RadioWatch::said(const RadioCall& call) {
    for (Track& t : tracks_)
        if (t.id == call.aircraftId)
            t.told = static_cast<std::uint16_t>(t.told | bit(momentOf(call.kind)));
}

void RadioWatch::later(const RadioCall& call) {
    // "Final" is made of either of two moments.
    const int moments = call.kind == RadioCallKind::Final
                            ? bit(Moment::FinalFar) | bit(Moment::FinalNear)
                            : bit(momentOf(call.kind));
    for (Track& t : tracks_)
        if (t.id == call.aircraftId) t.seen = static_cast<std::uint16_t>(t.seen & ~moments);
}

int RadioWatch::playerRunway(int field, const AirportFlow& flow) const {
    const RadioField& f = fields_[static_cast<std::size_t>(field)];
    if (!f.airport) return -1;
    const PlayerSeen& s = f.player.seen();
    if (s.doing == PlayerDoing::InPattern) return flow.field(field).runway;
    return s.doing == PlayerDoing::Passing ? -1 : s.runway;
}

}  // namespace fsim::traffic
