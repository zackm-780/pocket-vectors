#pragma once
// U6: challenges (docs/DATA.md section 9). A challenge is a scenario with a [challenge] section: a
// goal, a score and three medals. No GL, no UI.
//
//   Challenge          one file of assets/challenges/.
//   ChallengeRun       one flight of it: counts the airports and judges the end. No allocation
//                      except at a contact.
//   ChallengeBest      one row of conf/challenges.csv.
//   pickRandomLanding  RANDOM LANDING's airport and runway.

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "app/LandingScore.h"
#include "app/Scenario.h"
#include "core/AircraftProfile.h"

namespace fsim {

class NavDatabase;
struct Airport;
struct Runway;
namespace terrain {
class TerrainPack;
}

enum class ChallengeSkill { Landing, Crosswind, Instrument, Night, Glide, ShortField };
enum class ChallengeMeasure { Landing, TouchdownZone };  // what the score is
enum class Medal { None, Bronze, Silver, Gold };

constexpr int kChallengeTitleChars = 24, kChallengeBriefLines = 2, kChallengeBriefChars = 60;

struct Challenge {
    std::string id;  // the file's name without .ini: [a-z0-9_-]
    std::string title, brief[kChallengeBriefLines];
    int order = 0;
    ChallengeSkill skill = ChallengeSkill::Landing;
    int lengthMin = 0;                    // about how long it takes, for the list
    std::string landAirport, landRunway;  // the goal; no runway: any at that airport
    double maxMinutes = 0;                // of flight, up to the touchdown; 0 = no limit
    int minAirports = 1;                  // a tour: different airports landed at in one flight
    ChallengeMeasure measure = ChallengeMeasure::Landing;
    int bronze = 0, silver = 0, gold = 0;  // the score each medal needs
    Scenario scenario;                     // scenario.challengeId == id
};

// Lengths over the limits above are not an error: the screen cuts.
bool parseChallenge(const std::string& iniText, const std::string& id, Challenge& out,
                    std::string& error);
// The id is the file's name. The error is parseChallenge's, without the path.
bool loadChallenge(const std::string& path, Challenge& out, std::string& error);
// The .ini files of a folder by order, then id. Bad files are logged and left out, dot files are
// skipped, a missing folder is empty.
std::vector<Challenge> loadChallenges(const std::string& dir);

// ---- judging --------------------------------------------------------------------------------------

enum class ChallengeOutcome {
    InProgress,  // a tour goes on
    Passed,
    Crashed,
    OffRunway,
    WrongAirport,
    WrongRunway,
    TooSlow
};

struct ChallengeResult {
    ChallengeOutcome outcome = ChallengeOutcome::InProgress;
    int score = 0;              // by the challenge's measure; 0 unless Passed
    Medal medal = Medal::None;  // only when Passed
    int airports = 0;           // different airports landed at so far
};

int challengeScore(const Challenge& c, const LandingScore& landing);  // 0..100
Medal medalFor(const Challenge& c, int score);

// ---- conf/challenges.csv --------------------------------------------------------------------------

struct ChallengeBest {  // one row
    std::string id;
    int score = -1;  // best, -1 = never passed
    Medal medal = Medal::None;
    int tries = 0;
    std::string date;  // "YYYY-MM-DD" of the best score, else of the last try
};

// A missing file is empty, bad lines are skipped, a wrong header does not lose good rows.
std::vector<ChallengeBest> readChallengeResults(const std::string& path);
const ChallengeBest* findChallengeBest(const std::vector<ChallengeBest>& rows,
                                       const std::string& id);

struct ChallengeNews {          // what a finished try changed
    ChallengeBest before, now;  // before.tries 0 = first try
    bool newBest = false;       // a score above the one before (also the first one)
    bool newMedal = false;      // a better medal than the one before
};

// Adds one try. A worse or failed try keeps the best score, its medal and its date. Rewrites the
// file (writeFileAtomic), so a broken one is replaced; rows of other ids are kept. Empty path:
// nothing is written. A failed write is a warning, never fatal.
ChallengeNews recordChallenge(const std::string& path, const std::string& id,
                              const ChallengeResult& result, const std::string& date);

struct ChallengeDebrief {
    Challenge challenge;
    ChallengeResult result;
    ChallengeNews news;
};

// ---- one flight -----------------------------------------------------------------------------------

class ChallengeRun {
public:
    void begin(Challenge c);
    void stop() { active_ = false; }
    bool active() const { return active_; }  // a challenge is flown and not over
    const Challenge& challenge() const { return challenge_; }
    // LandingScorer::update() returned true. flightS: the flight's time so far.
    void onContact(const LandingScore& last, double flightS);
    // Stopped after a landing, or crashed.
    ChallengeResult judge(const LandingScore& last) const;

private:
    Challenge challenge_;
    bool active_ = false;
    std::vector<std::string> airports_;  // landed at, each once
    double contactS_ = 0;                // flight time of the last contact
};

// ---- screen text (upper case ASCII) ---------------------------------------------------------------

const char* medalLabel(Medal medal);  // "NO MEDAL" "BRONZE" "SILVER" "GOLD"
const char* challengeSkillLabel(ChallengeSkill skill);
// "LAND AT KOTH 05", at most 31 characters (Message::text).
std::string challengeGoalText(const Challenge& c);
// The debrief's medal line, at most 50 characters.
std::string challengeVerdict(const ChallengeDebrief& d);

// ---- RANDOM LANDING -------------------------------------------------------------------------------

// Landing distance over a 50 ft obstacle, estimated from Vref (0: 1.3 x Vs0, else 70 kt).
float landingDistanceFt(const AircraftProfile& profile);

constexpr float kRandomRunwayFactor = 1.3f, kRandomRadiusNm = 150.0f, kRandomFinalNm = 5.0f;

// Ground elevation (ft MSL) under a point, nullopt where the terrain pack has none. An empty
// function: the terrain is not checked.
using GroundElevFn = std::function<std::optional<float>(double latDeg, double lonDeg)>;

// The ground from the pack's tiles, read where asked (the finest level there): the terrain service
// only holds the tiles around the aircraft. Blocking file IO, for menus. `pack` must outlive it.
GroundElevFn packGroundElevFn(const terrain::TerrainPack& pack);

struct LandingSite {
    const Airport* airport = nullptr;
    const Runway* runway = nullptr;  // nullptr: none found
};

// Deterministic for a seed. A hard runway with surveyed geometry, at least neededFt past its
// displaced threshold, within kRandomRadiusNm of the point, with its 5 NM final clear of the
// ground. The airport exceptIdent only when no other one has such a runway, and the synthetic XTST
// only after that.
LandingSite pickRandomLanding(const NavDatabase& nav, double latDeg, double lonDeg, float neededFt,
                              const std::string& exceptIdent, const GroundElevFn& groundElevFt,
                              std::uint32_t seed);

}  // namespace fsim
