#pragma once
// A7: what is said on the radio (TRAFFIC.md section 10). RadioWatch looks at the airport traffic
// once a tick and makes a RadioCall when an aircraft's state changes: only who, what and where, no
// words. When its turn comes (RadioQueue) the call is looked at again, stillTrue() against the live
// state, and only then become facts and text of it, so the words are about the moment they are
// shown. A8 speaks from RadioFacts. What the player and the tower say to each other (A9) has its kinds,
// facts and rows here too, but comes from Tower.h, never from the watch.
// No allocation, except one string when an airport comes into reach.

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

#include "core/NavDatabase.h"
#include "traffic/AirportFlow.h"
#include "traffic/PlayerIntent.h"
#include "traffic/TrafficSystem.h"
#include "world/Atmosphere.h"

namespace fsim::traffic {

constexpr int kRadioRows = 2, kRadioRowChars = 50;  // the HUD's two rows
constexpr int kRadioNameLen = 17;                   // of a station, with the NUL
constexpr int kRadioTypeLen = 13;                   // "TWIN CESSNA", with the NUL

// The RADIO CHATTER setting. Key: calls about the player's runway or an aircraft within 5 NM.
enum class RadioChatter : std::uint8_t { Full, Key, Off };
const char* radioChatterName(RadioChatter c);  // "full", "key", "off"
bool parseRadioChatter(std::string_view text, RadioChatter& out);

enum class RadioCallKind : std::uint8_t {
    // The tower is open: the pilot's report, then instructions, each with a short read back.
    OnFinal,
    ClearedToLand,
    LineUpAndWait,
    ClearedForTakeoff,
    GoAround,
    ExitRunway,
    // No tower, or it is closed: pilots announce themselves.
    EnteringPattern,
    Downwind,
    Base,
    Final,
    ClearOfRunway,
    TakingRunway,
    GoingAround,
    // A9: the player to the tower. RadioCall::aircraftId is kPlayerId for these and the next.
    PlayerInbound,  // with where the player is; also the option
    PlayerReady,    // "READY FOR DEPARTURE 28R"
    PlayerGoingAround,
    PlayerSayAgain,
    PlayerLeaving,
    // A9: the tower to the player, with the player's read back.
    TowerInUse,     // "28R IN USE, WIND 280/8"
    TowerContinue,  // "28R, CONTINUE, TRAFFIC ON RUNWAY"
    TowerNumber,    // "28R, NUMBER 2, FOLLOW SKYHAWK ON 2 MILE FINAL"
    TowerLand,      // "28R CLEARED TO LAND", with the number and who to follow
    TowerTakeoff,   // "28R CLEARED FOR TAKEOFF"
    TowerHold,      // "HOLD SHORT 28R, TRAFFIC DEPARTING"
    TowerGoAround,  // "GO AROUND, TRAFFIC ON RUNWAY"
    TowerPattern,   // "ROGER, MAKE LEFT TRAFFIC 28R"
    TowerRoger,     // "ROGER", without a read back
    TowerUnable     // "UNABLE 28R, TOO SHORT"
};
constexpr int kRadioCallKinds = static_cast<int>(RadioCallKind::TowerUnable) + 1;
const char* radioCallKindName(RadioCallKind kind);  // for logs: "cleared to land"
// A9: the player talks, or is talked to.
inline bool playerSays(RadioCallKind kind) {
    return kind >= RadioCallKind::PlayerInbound && kind <= RadioCallKind::PlayerLeaving;
}
inline bool towerToPlayer(RadioCallKind kind) {
    return kind >= RadioCallKind::TowerInUse;
}
inline bool withTower(RadioCallKind kind) {
    return kind <= RadioCallKind::ExitRunway || playerSays(kind) || towerToPlayer(kind);
}

// An event: what has just changed.
struct RadioCall {
    std::uint32_t serial = 0;  // of the event, never given twice; 0: none
    RadioCallKind kind = RadioCallKind::Final;
    std::uint32_t aircraftId = 0;
    int field = -1;                    // AirportFlow::field ...
    const Airport* airport = nullptr;  // ... and what it was then: records are used again
    int runway = -1;                   // in that airport's Airport::runways
    double eventS = 0;                 // sim time
};

// Where the player is said to be, to others: "SKYHAWK ON FINAL".
enum class RadioPlayer : std::uint8_t { NotSaid, OnFinal, OnRunway };

// A9: where somebody is, as it is said. Of the player in its own call; in the tower's, of the one to
// follow or of the traffic that is the reason.
enum class RadioPlace : std::uint8_t {
    NotSaid,
    MilesOut,  // from the airport: "8 MILES SOUTH"
    Overhead,
    Final,  // "2 MILE FINAL", under 2 miles "FINAL"
    LeftBase,
    RightBase,
    LeftDownwind,
    RightDownwind,
    OnRunway,  // these two: only traffic
    Departing
};

// Everything the words are made of, true when the call is shown.
struct RadioFacts {
    RadioCallKind kind = RadioCallKind::Final;
    char station[kRadioNameLen] = {0};  // "NORTH BEND"
    char callSign[kCallSignLen] = {0};
    char runway[8] = {0};                // "28R", as the airport's data has it
    int side = 0;                        // of the pattern: -1 left, +1 right
    int miles = 0;                       // on final: to go, rounded; 0: not said (under 2)
    bool ils = false;                    // OnFinal: "ILS 28R"
    int number = 0;                      // ClearedToLand: next to land; said from 2 up
    bool option = false;                 // ClearedToLand, more circuits to come: "FOR THE OPTION"
    int windFromMagDeg = 0, windKt = 0;  // ClearedToLand; to 10 degrees (10..360) and 1 kt
    RadioPlayer player = RadioPlayer::NotSaid;
    char playerType[kRadioTypeLen] = {0};  // "SKYHAWK"
    // A9. callSign is the player's, runway the one the call is about; number, option, side and the
    // wind as above.
    RadioPlace place = RadioPlace::NotSaid;
    int placeMiles = 0;         // MilesOut: 1 or more. Final: said from 2 up
    int placeCompass8 = 0;      // MilesOut: from the airport, magnetic; 0 north, 1 northeast ..
    char placeRunway[8] = {0};  // the traffic's runway when it is not `runway`
    char followType[kRadioTypeLen] = {
        0};                 // TowerNumber, TowerLand: "FOLLOW SKYHAWK"; empty: nobody
    bool onRunway = false;  // TowerHold: "HOLD POSITION", not "HOLD SHORT 28R"
    bool notPaved = false;  // TowerUnable: "NOT PAVED", not "TOO SHORT"
};

struct RadioText {
    struct Row {
        char text[kRadioRowChars + 1] = {0};
        int stationAt = 0, stationLen = 0;  // the part in the accent color
        bool readBack = false;              // the pilot repeats the tower: drawn dimmer
    };
    std::array<Row, kRadioRows> rows;  // an empty text: not used
    int chars() const;                 // of both rows
};
// Always fits: with long names the full station, then "TOWER:", then the wind is left out.
void radioText(const RadioFacts& facts, RadioText& out);

// "PORTLAND-HILLSBORO" -> "HILLSBORO": radioName() cut to what fits, whole words from the front.
void radioStationName(std::string_view name, char (&out)[kRadioNameLen]);
// What others call the player's aircraft, by profile id: "c172p" -> "SKYHAWK".
void radioTypeName(std::string_view profileId, char (&out)[kRadioTypeLen]);
// A wind as it is given on the radio: magnetic, to 10 degrees (360, not 0) and 1 kt; calm: 0, 0.
void radioWind(const TrafficWind& wind, float magVarDeg, int& fromMagDeg, int& kt);

struct RadioConditions {
    TrafficWind surface;
    std::optional<world::UtcTime> startUtc;  // at sim time 0; unset: a tower is always open
    const NavDatabase* nav = nullptr;        // magnetic variation; must outlive the radio
    std::string_view playerProfileId;        // only read by configure()
    // A9: what a clearance has to be flyable for.
    const TerrainQuery* terrain = nullptr;    // must outlive the radio; nullptr: flat
    const TrafficType* playerType = nullptr;  // of types.ini; must outlive the radio; nullptr: any
    // A9: the setting. Nothing ticks then, so the button's answer is known from here.
    bool trafficOff = false;
};

// The live state, after TrafficSystem::tick.
struct RadioScene {
    const TrafficSystem& traffic;
    const AirportFlow& flow;
    const PlayerView& player;
    double simTimeS = 0;
};

// One of AirportFlow's airports, as the radio knows it. Same index.
struct RadioField {
    const Airport* airport = nullptr;  // nullptr: a free record
    char name[kRadioNameLen] = {0};
    bool towerOpen = false;  // now
    float magVarDeg = 0;
    FieldRunways runways;
    PlayerIntent player;
};

class RadioWatch {
public:
    using Calls = std::array<RadioCall, kMaxTraffic>;

    void configure(const RadioConditions& conditions);  // and forget()
    void forget();  // everything seen so far, but not the serials
    // Once a traffic tick. What has changed since the last one goes into out, at most one call for
    // each aircraft; returns how many. What is already so when an aircraft or its airport is first
    // seen is no change, except that it may be cleared to land: that is still to come.
    int update(const RadioScene& scene, Calls& out);

    // Whether the words of the call would be true now: the aircraft is there, still does that, on
    // the same runway, the runway book agrees and the tower is still open (or closed).
    bool stillTrue(const RadioCall& call, const RadioScene& scene) const;
    // Of a call that is still true.
    void facts(const RadioCall& call, const RadioScene& scene, RadioFacts& out) const;
    // It is being said.
    void said(const RadioCall& call);
    // It is not wanted yet: it is made again, for as long as what it says is so.
    void later(const RadioCall& call);

    const RadioField& field(int i) const { return fields_[static_cast<std::size_t>(i)]; }
    // The runway the player is on, lands on, leaves or holds short of; in the pattern the one in
    // use. -1: none.
    int playerRunway(int field, const AirportFlow& flow) const;

private:
    // The states a call is made of, whether or not there is a tower.
    enum class Moment : std::uint8_t {
        Entering,  // on the 45 to the downwind
        Downwind,
        Base,
        FinalFar,   // 8 NM or less to go
        FinalNear,  // straight in, 3 NM or less; from a circuit: on final
        Clearance,  // the book lets it land, 5 NM or less to go
        LineUp,     // rolling onto the runway to take off
        Held,       // stopped on the runway on the way to that
        Around,     // going around, or broken off on short final
        Exit,       // landed for good and slow
        Clear,      // off the runway it landed on
        Count
    };
    static constexpr int kMoments = static_cast<int>(Moment::Count);
    static constexpr std::uint16_t bit(Moment m) {
        return static_cast<std::uint16_t>(1u << static_cast<int>(m));
    }
    // What is remembered of the aircraft in a slot of the pool.
    struct Track {
        std::uint32_t id = 0;
        const Airport* airport = nullptr;
        FlowPhase phase = FlowPhase::Approach;
        int goArounds = 0;
        std::uint16_t seen = 0;       // moments of this approach or departure that have come
        std::uint16_t told = 0;       // ... and were said
        double aroundS = -1;          // when it last went around, -1: not in this approach
        double closeS = -1;           // when it was last on base or final near in, -1: not
        double heldS = 0;             // how long it has stood while lining up
        bool landYes = false;         // the book's last answer to "may it land?" ...
        std::uint32_t askedTick = 0;  // ... and when it was given, 0: never asked
        bool turned = false;          // turnedAway() when it was last on base or final
    };

    // shown: whether the words still fit, which for some is longer than it takes to notice.
    bool holds(Moment m, int slot, const RadioScene& scene, bool shown) const;
    static std::optional<RadioCallKind> kindOf(Moment m, bool towerOpen);
    static Moment momentOf(RadioCallKind kind);  // Final: FinalFar
    static bool mayLand(int slot, const RadioScene& scene);
    // mayLand() for update(): asked at once the first time, then once a second for each slot.
    bool askLand(int slot, const RadioScene& scene);
    // The flow has sent it another way, though it still looks to be on base or final.
    bool turnedAway(int slot, const RadioScene& scene) const;
    // One that was turned away has not left the final ahead of this one yet.
    bool finalNotLeft(int slot, const RadioScene& scene) const;
    void follow(int slot, const RadioScene& scene, bool fresh);
    void lookAtFields(const RadioScene& scene);

    std::array<RadioField, kMaxFlowFields> fields_{};
    std::array<Track, kMaxTraffic> tracks_{};
    TrafficWind surface_;
    std::optional<world::UtcTime> startUtc_;
    const NavDatabase* nav_ = nullptr;
    char playerType_[kRadioTypeLen] = {0};
    std::uint32_t lastSerial_ = 0;
    std::uint32_t ticks_ = 0;  // of update()
    double towerS_ = -1e9;     // when the towers were last looked at
};

}  // namespace fsim::traffic
