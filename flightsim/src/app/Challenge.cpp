#include "app/Challenge.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <utility>

#include "app/Settings.h"  // writeFileAtomic
#include "core/Geo.h"
#include "core/Ini.h"
#include "core/Log.h"
#include "core/NavDatabase.h"
#include "core/Paths.h"
#include "core/SyntheticNavDb.h"
#include "core/Units.h"
#include "world/terrain/TerrainPack.h"

namespace fsim {
namespace {

// ---- the words ------------------------------------------------------------------------------------
struct SkillWord {
    const char* word;
    const char* label;
};
constexpr SkillWord kSkills[] = {
    // order of ChallengeSkill
    {"landing", "LANDING"}, {"crosswind", "CROSSWIND"},    {"instrument", "INSTRUMENT"},
    {"night", "NIGHT"},     {"glide", "ENGINE-OUT GLIDE"}, {"short_field", "SHORT FIELD"},
};
struct MedalWord {
    const char* word;  // in the results file
    const char* label;
};
constexpr MedalWord kMedals[] = {
    // order of Medal
    {"none", "NO MEDAL"},
    {"bronze", "BRONZE"},
    {"silver", "SILVER"},
    {"gold", "GOLD"},
};
constexpr const char* kResultsHeader = "id,best_score,medal,tries,date";
constexpr int kResultsColumns = 5;

// ---- RANDOM LANDING's numbers ---------------------------------------------------------------------
constexpr double kGlideDeg = 3.0, kThresholdHeightFt = 50.0;
constexpr double kFlareS = 2.0;
constexpr double kPistonBrakeFtps2 = 7.0, kOtherBrakeFtps2 = 8.0;
constexpr float kNoVrefKt = 70.0f;
constexpr double kFinalStepNm = 0.25, kFinalFirstNm = 0.5;
constexpr double kMaxClearanceFt = 500.0;
constexpr size_t kPackTilesKept = 6;  // a 5 NM final crosses two or three
// ---------------------------------------------------------------------------------------------------

bool validId(const std::string& id) {
    return !id.empty() && std::all_of(id.begin(), id.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
    });
}

bool sameIdent(const std::string& a, const std::string& b) {
    return toLower(a) == toLower(b);
}

bool intField(const std::string& s, int lo, int hi, int& out) {
    const char* end = s.data() + s.size();
    const auto [ptr, ec] = std::from_chars(s.data(), end, out);
    return ec == std::errc{} && ptr == end && out >= lo && out <= hi;
}

bool parseResultsRow(const std::string& line, ChallengeBest& out) {
    const std::vector<std::string> f = splitTrim(line, ',');
    if (f.size() != kResultsColumns || !validId(f[0])) return false;
    ChallengeBest b;
    b.id = f[0];
    if (f[1] != "-" && !intField(f[1], 0, 100, b.score)) return false;
    const auto medal = std::find_if(std::begin(kMedals), std::end(kMedals),
                                    [&](const MedalWord& m) { return f[2] == m.word; });
    if (medal == std::end(kMedals)) return false;
    b.medal = static_cast<Medal>(medal - std::begin(kMedals));
    if (!intField(f[3], 1, std::numeric_limits<int>::max() - 1, b.tries)) return false;
    b.date = f[4];
    out = std::move(b);
    return true;
}

std::string resultsRow(const ChallengeBest& b) {
    return b.id + "," + (b.score < 0 ? "-" : std::to_string(b.score)) + "," +
           kMedals[static_cast<int>(b.medal)].word + "," + std::to_string(b.tries) + "," + b.date;
}

bool goodRunway(const Runway& r, float neededFt) {
    return r.hard && !r.approxGeometry && r.lengthFt - r.displacedFt >= neededFt;
}

// The final keeps min(500 ft, half its height above the threshold) over the ground.
bool finalClear(const Runway& r, const GroundElevFn& groundElevFt) {
    if (!groundElevFt) return true;
    const double outboundRad = degToRad(r.headingTrueDeg) + kPi;
    for (double distNm = kFinalFirstNm; distNm <= kRandomFinalNm; distNm += kFinalStepNm) {
        double latDeg = 0, lonDeg = 0;
        destinationPoint(r.thrLatDeg, r.thrLonDeg, outboundRad, nmToM(distNm), latDeg, lonDeg);
        const std::optional<float> elevFt = groundElevFt(latDeg, lonDeg);
        if (!elevFt) return false;
        const double heightFt = kThresholdHeightFt + nmToFt(distNm) * std::tan(degToRad(kGlideDeg));
        const double clearanceFt = std::min(kMaxClearanceFt, heightFt * 0.5);
        if (r.thrElevFt + heightFt - *elevFt < clearanceFt) return false;
    }
    return true;
}

// Puts a random one of v[i..] at i (a shuffle that stops when the caller does). rng() % n rather
// than a distribution: the same on every standard library.
template <class T> const T& drawNext(std::vector<T>& v, size_t i, std::mt19937& rng) {
    std::swap(v[i], v[i + rng() % (v.size() - i)]);
    return v[i];
}

}  // namespace

// ---- the file -------------------------------------------------------------------------------------

bool parseChallenge(const std::string& iniText, const std::string& id, Challenge& out,
                    std::string& error) {
    Ini ini;
    ini.loadText(iniText);
    if (!ini.hasSection("challenge")) {
        error = "no [challenge] section";
        return false;
    }
    Challenge c;
    if (!validId(id)) {
        error = "bad challenge id '" + id + "' (a-z, 0-9, _ and - only)";
        return false;
    }
    c.id = id;
    if (!parseScenario(iniText, c.scenario, error)) return false;
    c.scenario.challengeId = id;

    c.title = ini.getString("challenge", "title");
    const std::vector<std::string> brief = splitTrim(ini.getString("challenge", "brief"), '|');
    for (size_t i = 0; i < brief.size() && i < kChallengeBriefLines; ++i) c.brief[i] = brief[i];
    c.order = ini.getInt("challenge", "order");
    c.lengthMin = ini.getInt("challenge", "minutes");
    const std::vector<std::string> goal = splitTrim(ini.getString("challenge", "land_at"), ',');
    c.landAirport = goal[0];
    if (goal.size() > 1) c.landRunway = goal[1];
    c.maxMinutes = ini.getDouble("challenge", "max_minutes");
    c.minAirports = ini.getInt("challenge", "min_airports", 1);
    c.bronze = ini.getInt("challenge", "bronze");
    c.silver = ini.getInt("challenge", "silver");
    c.gold = ini.getInt("challenge", "gold");

    const std::string skill = toLower(ini.getString("challenge", "skill", kSkills[0].word));
    const auto known = std::find_if(std::begin(kSkills), std::end(kSkills),
                                    [&](const SkillWord& s) { return skill == s.word; });
    const std::string measure = toLower(ini.getString("challenge", "score", "landing"));
    if (measure == "touchdown_zone") c.measure = ChallengeMeasure::TouchdownZone;

    if (c.title.empty())
        error = "no title";
    else if (known == std::end(kSkills))
        error = "unknown skill '" + skill + "'";
    else if (measure != "landing" && measure != "touchdown_zone")
        error = "unknown score '" + measure + "'";
    else if (c.landAirport.empty() && c.minAirports < 2)
        error = "no land_at";
    else if (c.lengthMin < 1)
        error = "minutes must be 1 or more";
    else if (c.maxMinutes < 0)
        error = "max_minutes must not be negative";
    else if (c.minAirports < 1)
        error = "min_airports must be 1 or more";
    else if (!(0 < c.bronze && c.bronze < c.silver && c.silver < c.gold && c.gold <= 100))
        error = "medals must be 0 < bronze < silver < gold <= 100";
    else {
        c.skill = static_cast<ChallengeSkill>(known - std::begin(kSkills));
        out = std::move(c);
        return true;
    }
    return false;
}

bool loadChallenge(const std::string& path, Challenge& out, std::string& error) {
    std::string text;
    if (!readTextFile(path, text)) {
        error = "cannot open the file";
        return false;
    }
    return parseChallenge(text, std::filesystem::path(path).stem().string(), out, error);
}

std::vector<Challenge> loadChallenges(const std::string& dir) {
    std::vector<Challenge> out;
    std::error_code ec;
    for (const auto& de : std::filesystem::directory_iterator(dir, ec)) {
        const std::filesystem::path& p = de.path();
        if (p.extension() != ".ini" || p.filename().string().front() == '.') continue;
        Challenge c;
        std::string error;
        if (loadChallenge(p.string(), c, error))
            out.push_back(std::move(c));
        else
            LOG_WARN("challenge %s left out: %s", p.string().c_str(), error.c_str());
    }
    std::sort(out.begin(), out.end(), [](const Challenge& a, const Challenge& b) {
        return a.order != b.order ? a.order < b.order : a.id < b.id;
    });
    return out;
}

// ---- judging --------------------------------------------------------------------------------------

int challengeScore(const Challenge& c, const LandingScore& landing) {
    if (c.measure == ChallengeMeasure::Landing) return landing.total;
    const LandingPart zone = LandingPart::TouchdownZone;
    return static_cast<int>(
        std::lround(100.0 * landing.points[static_cast<int>(zone)] / landingMaxPoints(zone)));
}

Medal medalFor(const Challenge& c, int score) {
    if (score >= c.gold) return Medal::Gold;
    if (score >= c.silver) return Medal::Silver;
    return score >= c.bronze ? Medal::Bronze : Medal::None;
}

void ChallengeRun::begin(Challenge c) {
    challenge_ = std::move(c);
    airports_.clear();
    contactS_ = 0;
    active_ = true;
}

void ChallengeRun::onContact(const LandingScore& last, double flightS) {
    if (!active_) return;
    contactS_ = flightS;
    if (last.crashed || !last.contact.onRunway) return;
    if (std::find(airports_.begin(), airports_.end(), last.contact.airportIdent) == airports_.end())
        airports_.push_back(last.contact.airportIdent);
}

ChallengeResult ChallengeRun::judge(const LandingScore& last) const {
    const Challenge& c = challenge_;
    ChallengeResult r;
    r.airports = static_cast<int>(airports_.size());
    if (last.crashed) {
        r.outcome = ChallengeOutcome::Crashed;
    } else if (!last.contact.onRunway) {
        r.outcome = ChallengeOutcome::OffRunway;
    } else if (c.maxMinutes > 0 && contactS_ > c.maxMinutes * 60.0) {
        r.outcome = ChallengeOutcome::TooSlow;
    } else if (r.airports < c.minAirports) {
        r.outcome = ChallengeOutcome::InProgress;
    } else if (!c.landAirport.empty() && !sameIdent(last.contact.airportIdent, c.landAirport)) {
        r.outcome = ChallengeOutcome::WrongAirport;
    } else if (!c.landRunway.empty() && !sameIdent(last.contact.runwayIdent, c.landRunway)) {
        r.outcome = ChallengeOutcome::WrongRunway;
    } else {
        r.outcome = ChallengeOutcome::Passed;
        r.score = challengeScore(c, last);
        r.medal = medalFor(c, r.score);
    }
    return r;
}

// ---- results --------------------------------------------------------------------------------------

std::vector<ChallengeBest> readChallengeResults(const std::string& path) {
    std::vector<ChallengeBest> rows;
    std::ifstream in(path, std::ios::binary);
    std::string line;
    while (in && std::getline(in, line)) {
        ChallengeBest b;
        if (!parseResultsRow(line, b)) continue;  // header or damaged
        const auto same = std::find_if(rows.begin(), rows.end(),
                                       [&](const ChallengeBest& r) { return r.id == b.id; });
        if (same == rows.end())
            rows.push_back(std::move(b));
        else if (b.score > same->score)
            *same = std::move(b);
    }
    return rows;
}

const ChallengeBest* findChallengeBest(const std::vector<ChallengeBest>& rows,
                                       const std::string& id) {
    for (const ChallengeBest& r : rows)
        if (r.id == id) return &r;
    return nullptr;
}

ChallengeNews recordChallenge(const std::string& path, const std::string& id,
                              const ChallengeResult& result, const std::string& date) {
    std::vector<ChallengeBest> rows = readChallengeResults(path);
    auto row =
        std::find_if(rows.begin(), rows.end(), [&](const ChallengeBest& r) { return r.id == id; });
    if (row == rows.end()) {
        ChallengeBest fresh;
        fresh.id = id;
        row = rows.insert(rows.end(), fresh);
    }
    ChallengeNews news;
    news.before = *row;
    ++row->tries;
    news.newBest = result.outcome == ChallengeOutcome::Passed && result.score > row->score;
    if (news.newBest) row->score = result.score;
    if (news.newBest || row->score < 0) row->date = date;
    news.newMedal = result.medal > row->medal;
    if (news.newMedal) row->medal = result.medal;
    news.now = *row;

    if (!path.empty()) {
        std::string text = std::string(kResultsHeader) + "\n";
        for (const ChallengeBest& r : rows) text += resultsRow(r) + "\n";
        if (!writeFileAtomic(path, text)) LOG_WARN("challenge: cannot write %s", path.c_str());
    }
    return news;
}

// ---- screen text ----------------------------------------------------------------------------------

const char* medalLabel(Medal medal) {
    return kMedals[static_cast<int>(medal)].label;
}

const char* challengeSkillLabel(ChallengeSkill skill) {
    return kSkills[static_cast<int>(skill)].label;
}

std::string challengeGoalText(const Challenge& c) {
    std::string place = c.landAirport;
    if (!c.landRunway.empty()) place += " " + c.landRunway;
    if (c.minAirports < 2) return "LAND AT " + place;
    const std::string count = std::to_string(c.minAirports) + " AIRPORTS";
    return c.landAirport.empty() ? "LAND AT " + count : count + ", LAST " + place;
}

std::string challengeVerdict(const ChallengeDebrief& d) {
    const Challenge& c = d.challenge;
    const ChallengeResult& r = d.result;
    switch (r.outcome) {
    case ChallengeOutcome::InProgress: return "";  // no debrief
    case ChallengeOutcome::Crashed: return "NO MEDAL: YOU CRASHED";
    case ChallengeOutcome::OffRunway: return "NO MEDAL: OFF THE RUNWAY";
    case ChallengeOutcome::WrongAirport:
    case ChallengeOutcome::WrongRunway: return "NO MEDAL: " + challengeGoalText(c);
    case ChallengeOutcome::TooSlow: {
        char text[48];
        std::snprintf(text, sizeof text, "NO MEDAL: OVER %g MINUTES", c.maxMinutes);
        return text;
    }
    case ChallengeOutcome::Passed: break;
    }
    std::string out;
    if (c.measure == ChallengeMeasure::TouchdownZone)
        out = "ZONE " + std::to_string(r.score) + ": ";
    if (r.medal == Medal::None)
        out += medalLabel(r.medal);
    else if (d.news.newMedal)
        out += std::string("NEW MEDAL: ") + medalLabel(r.medal);
    else
        out += std::string(medalLabel(r.medal)) + " MEDAL";
    if (r.medal != Medal::Gold) {
        const int next = static_cast<int>(r.medal) + 1;
        const int needed[] = {c.bronze, c.silver, c.gold};
        out += std::string("   ") + medalLabel(static_cast<Medal>(next)) + " FROM " +
               std::to_string(needed[next - 1]);
    }
    return out;
}

// ---- RANDOM LANDING -------------------------------------------------------------------------------

float landingDistanceFt(const AircraftProfile& p) {
    const float vrefKt = p.vrefKt > 0 ? p.vrefKt : p.vs0Kt > 0 ? 1.3f * p.vs0Kt : kNoVrefKt;
    const double vFtps = ktToFps(vrefKt);
    const double airFt = kThresholdHeightFt / std::tan(degToRad(kGlideDeg));
    const double brakeFtps2 =
        p.category == AircraftCategory::Piston ? kPistonBrakeFtps2 : kOtherBrakeFtps2;
    return static_cast<float>(airFt + vFtps * kFlareS + vFtps * vFtps / (2.0 * brakeFtps2));
}

GroundElevFn packGroundElevFn(const terrain::TerrainPack& pack) {
    using Tile = std::shared_ptr<const terrain::TerrainTile>;
    auto kept = std::make_shared<std::vector<Tile>>();  // the last tiles read, oldest first
    return [&pack, kept](double latDeg, double lonDeg) -> std::optional<float> {
        // A void or a damaged tile: the next coarser level answers, as in the terrain service.
        for (int k = pack.finestLevelAt(latDeg, lonDeg); k >= 0; --k) {
            const terrain::TileId id = terrain::tileAt(k, latDeg, lonDeg);
            if (!pack.hasTile(id)) continue;
            const auto hit = std::find_if(kept->begin(), kept->end(),
                                          [&](const Tile& t) { return t->id == id; });
            Tile tile = hit != kept->end() ? *hit : nullptr;
            if (!tile) {
                std::string error;
                tile = pack.loadTile(id, false, error);
                if (!tile) continue;
                if (kept->size() >= kPackTilesKept) kept->erase(kept->begin());
                kept->push_back(tile);
            }
            float elevM = 0;
            if (tile->sampleHeightM(latDeg, lonDeg, elevM)) return static_cast<float>(mToFt(elevM));
        }
        return std::nullopt;
    };
}

LandingSite pickRandomLanding(const NavDatabase& nav, double latDeg, double lonDeg, float neededFt,
                              const std::string& exceptIdent, const GroundElevFn& groundElevFt,
                              std::uint32_t seed) {
    std::vector<const Airport*> tiers[3];  // any other airport, exceptIdent, XTST
    for (const Airport* a :
         nav.nearestAirports(latDeg, lonDeg, std::numeric_limits<int>::max(), kRandomRadiusNm)) {
        if (std::none_of(a->runways.begin(), a->runways.end(),
                         [&](const Runway& r) { return goodRunway(r, neededFt); }))
            continue;
        tiers[a->ident == SyntheticNavDb::kIdent ? 2
              : a->ident == exceptIdent          ? 1
                                                 : 0]
            .push_back(a);
    }
    std::mt19937 rng(seed);
    std::vector<const Runway*> runways;
    for (std::vector<const Airport*>& tier : tiers) {
        for (size_t i = 0; i < tier.size(); ++i) {
            const Airport* a = drawNext(tier, i, rng);
            runways.clear();
            for (const Runway& r : a->runways)
                if (goodRunway(r, neededFt)) runways.push_back(&r);
            for (size_t k = 0; k < runways.size(); ++k) {
                const Runway* r = drawNext(runways, k, rng);
                if (finalClear(*r, groundElevFt)) return {a, r};
            }
        }
    }
    return {};
}

}  // namespace fsim
