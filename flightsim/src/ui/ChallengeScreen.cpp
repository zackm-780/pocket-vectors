// U6: the CHALLENGES screen (main menu, under NEW FLIGHT). One row per challenge of the challenge
// folder with its length and best medal, RANDOM LANDING last, and the selected row's details under
// the list. A flies it at once, B goes back. The files and the results are read when it opens.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <random>

#include "core/SyntheticNavDb.h"  // findRunway
#include "core/Units.h"
#include "ui/MenuScreens.h"
#include "ui/UiPainter.h"

namespace fsim {
namespace {

using namespace challengelayout;
using uilayout::kContentW;
using uilayout::kContentX;
using uilayout::kListTop;

constexpr float kShownVisibilityM = 10000.0f;  // worse visibility is named
constexpr double kNightSunDeg = -6.0, kLowSunDeg = 6.0;
constexpr double kNoonHourAngleDeg = 15.0;  // an hour around solar noon

std::string upperCopy(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

// The approach's title at the start runway, nullopt when this pack does not have it.
std::optional<std::string> approachTitleOf(const MenuSystem& m, const Scenario& s) {
    for (const ApproachChoice& a : approachChoices(m.nav(), s.airportIdent, s.runwayIdent,
                                                   m.env().navDir, m.approachProvider()))
        if (a.id == s.approachId) return a.title;
    return std::nullopt;
}

// Joins the parts, three spaces apart, into as many small lines as the width needs.
void addWrapped(std::vector<std::string>& lines, const std::vector<std::string>& parts) {
    const size_t maxChars = static_cast<size_t>(kContentW / StrokeFont::advancePx(TextSize::S));
    std::string line;
    for (const std::string& p : parts) {
        if (!line.empty() && line.size() + 3 + p.size() > maxChars) {
            lines.push_back(line);
            line.clear();
        }
        line += (line.empty() ? "" : "   ") + p;
    }
    if (!line.empty()) lines.push_back(line);
}

std::string startText(const Scenario& s) {
    char b[32];
    if (s.startKind == "final") {
        std::snprintf(b, sizeof b, "%g NM FINAL", s.distanceNm);
    } else if (s.startKind == "cruise") {
        const int ft = static_cast<int>(std::lround(s.altitudeFt));
        if (ft <= 0) return "IN THE AIR";
        if (ft < 1000)
            std::snprintf(b, sizeof b, "AT %d FT", ft);
        else
            std::snprintf(b, sizeof b, "AT %d,%03d FT", ft / 1000, ft % 1000);
    } else {
        return "ON THE RUNWAY";
    }
    return b;
}

const char* coverWords(world::CloudCover c) {
    switch (c) {
    case world::CloudCover::Few: return "FEW CLOUDS";
    case world::CloudCover::Scattered: return "SCATTERED CLOUDS";
    case world::CloudCover::Broken: return "BROKEN CLOUDS";
    case world::CloudCover::Overcast: break;
    }
    return "OVERCAST";
}

// By the sun at the start airport.
const char* timeOfDayWords(const Scenario& s, const Airport& a) {
    world::UtcTime t;
    if (!world::parseUtc(s.timeUtc, t)) t = defaultStartUtc(a.lonDeg);
    const world::SolarPosition sun = world::solarPosition(t);
    const double sunDeg = radToDeg(world::sunAngles(sun, a.latDeg, a.lonDeg).elevationRad);
    const double hourAngleDeg = std::remainder(a.lonDeg - sun.subsolarLonDeg, 360.0);
    if (sunDeg < kNightSunDeg) return "NIGHT";
    if (sunDeg <= kLowSunDeg) return hourAngleDeg < 0 ? "DAWN" : "DUSK";
    if (std::fabs(hourAngleDeg) <= kNoonHourAngleDeg) return "NOON";
    return hourAngleDeg < 0 ? "MORNING" : "AFTERNOON";
}

// The scenario's own clouds, visibility and wind, and the time of day.
std::vector<std::string> weatherParts(const Scenario& s, const Airport& a, const Runway& rwy) {
    std::vector<std::string> out;
    char b[64];
    if (s.clouds.set) {
        const auto low = std::min_element(
            s.clouds.layers.begin(), s.clouds.layers.end(),
            [](const auto& x, const auto& y) { return x.baseAglFt < y.baseAglFt; });
        if (low == s.clouds.layers.end()) {
            out.push_back("CLEAR SKY");
        } else {
            std::snprintf(b, sizeof b, "%s %.0f FT", coverWords(low->cover),
                          static_cast<double>(low->baseAglFt));
            out.push_back(b);
        }
    }
    if (s.weather.visibilityM && *s.weather.visibilityM < kShownVisibilityM) {
        std::snprintf(b, sizeof b, "VISIBILITY %g KM",
                      std::round(*s.weather.visibilityM / 100.0) / 10.0);
        out.push_back(b);
    }
    const float windKt = s.weather.windKt.value_or(s.windSpeedKt);
    if (windKt > 0) {
        const float fromTrueDeg = s.weather.windFromTrueDeg.value_or(s.windFromTrueDeg);
        const double offDeg = std::remainder(fromTrueDeg - rwy.headingTrueDeg, 360.0);
        const char* side = std::fabs(offDeg) <= 30   ? "FROM AHEAD"
                           : std::fabs(offDeg) > 150 ? "FROM BEHIND"
                           : offDeg < 0              ? "FROM THE LEFT"
                                                     : "FROM THE RIGHT";
        std::snprintf(b, sizeof b, "WIND %.0f KT %s", static_cast<double>(windKt), side);
        out.push_back(b);
    } else {
        out.push_back("NO WIND");
    }
    if (s.weather.gustKt && *s.weather.gustKt > windKt) {
        std::snprintf(b, sizeof b, "GUSTS %.0f KT", static_cast<double>(*s.weather.gustKt));
        out.push_back(b);
    }
    out.push_back(timeOfDayWords(s, a));
    return out;
}

std::string aircraftName(const MenuSystem& m, const std::string& id) {
    const AircraftEntry* e = m.aircraftEntry(id);
    return upperCopy(e ? e->displayName : id);
}

std::string medalsLine(const Challenge& c, const ChallengeBest* best) {
    char b[96];
    std::snprintf(b, sizeof b, "BRONZE %d   SILVER %d   GOLD %d", c.bronze, c.silver, c.gold);
    std::string out = b;
    if (!best)
        std::snprintf(b, sizeof b, "NOT FLOWN YET");
    else if (best->score < 0)
        std::snprintf(b, sizeof b, "NOT PASSED, %d %s", best->tries,
                      best->tries == 1 ? "TRY" : "TRIES");
    else
        std::snprintf(b, sizeof b, "BEST %d, %d %s", best->score, best->tries,
                      best->tries == 1 ? "TRY" : "TRIES");
    return out + "   " + b;
}

ChallengeItem challengeItem(const MenuSystem& m, const Challenge& c, const ChallengeBest* best) {
    ChallengeItem item;
    item.challenge = c;
    item.title = fitText(upperCopy(c.title), kChallengeTitleChars);
    item.length = std::to_string(c.lengthMin) + " MIN";
    item.flyable = challengeFlyable(m, c);
    if (best) item.medal = best->medal;
    if (!item.flyable)
        item.medalText = "NOT IN THIS DATA PACK";
    else if (item.medal != Medal::None)
        item.medalText = std::string(medalLabel(item.medal)) +
                         (best->score < 0 ? std::string() : " " + std::to_string(best->score));
    else
        item.medalText = best && best->score >= 0 ? std::to_string(best->score) : "-";
    const int briefChars = static_cast<int>(kContentW / StrokeFont::advancePx(TextSize::M));
    for (int i = 0; i < kChallengeBriefLines; ++i)
        item.brief[i] = fitText(upperCopy(c.brief[i]), briefChars);
    if (!item.flyable) return item;  // a dimmed row is never selected

    const Scenario& s = c.scenario;
    const Airport& from = *m.nav().findAirport(s.airportIdent);
    const bool inAir = s.startKind == "cruise";
    std::vector<std::string> parts = {aircraftName(m, s.aircraftId),
                                      inAir ? from.ident : from.ident + " " + s.runwayIdent,
                                      startText(s)};
    if (!s.approachId.empty())
        parts.push_back(upperCopy(approachTitleOf(m, s).value_or(s.approachId)));
    // The goal, when it is not simply this runway.
    if (inAir || c.minAirports > 1 || c.landAirport != s.airportIdent)
        parts.push_back(challengeGoalText(c));
    addWrapped(item.info, parts);
    addWrapped(item.info, weatherParts(s, from, *findRunway(from, s.runwayIdent)));
    item.info.push_back(medalsLine(c, best));
    std::vector<std::string> notes;
    if (c.measure == ChallengeMeasure::TouchdownZone) notes.push_back("SCORE: TOUCHDOWN ZONE ONLY");
    if (c.maxMinutes > 0) {
        char b[48];
        std::snprintf(b, sizeof b, "TIME LIMIT %g MINUTES", c.maxMinutes);
        notes.push_back(b);
    }
    addWrapped(item.info, notes);
    return item;
}

ChallengeItem randomItem(const MenuSystem& m) {
    ChallengeItem item;
    item.title = "RANDOM LANDING";
    char b[96];
    std::snprintf(b, sizeof b, "A RUNWAY WITHIN %.0f NM OF %s, FROM %.0f NM OUT.",
                  static_cast<double>(kRandomRadiusNm), m.setup().airportIdent.c_str(),
                  static_cast<double>(kRandomFinalNm));
    item.brief[0] = b;
    item.brief[1] = "THE TIME OF DAY AND THE WEATHER ARE A SURPRISE.";
    item.info = {aircraftName(m, m.setup().aircraftId),
                 "NO MEDAL. THE SCORE GOES IN THE FLIGHT LOG."};
    return item;
}

class ChallengeScreen : public Screen {
public:
    ChallengeScreen(const MenuSystem& m, const std::string& selectId)
        : list_(challengeList(m, selectId)) {
        const int n = static_cast<int>(list_.items.size());
        nav_ = ListNav(n, std::min(n, kRows));
        std::vector<char> disabled;
        for (const ChallengeItem& i : list_.items) {
            disabled.push_back(i.flyable ? 0 : 1);
            rows_.push_back({i.title, "", i.flyable});
        }
        nav_.setDisabled(std::move(disabled));
        nav_.select(list_.selected);
    }
    ScreenId id() const override { return ScreenId::Challenges; }

    void update(const MenuInput& in, MenuSystem& m) override {
        nav_.handle(in);
        if (in.back) {
            m.pop();
            return;
        }
        if (!in.accept) return;
        const ChallengeItem& item = list_.items[static_cast<size_t>(nav_.selected())];
        MenuResult res;
        res.action = MenuAction::StartFlight;
        if (item.challenge) {
            res.scenario = item.challenge->scenario;
        } else {
            std::random_device seed;
            const std::optional<Scenario> s = m.randomLandingScenario(seed());
            if (!s) {
                m.push(makeConfirmScreen("NO RUNWAY IN RANGE FOR THIS AIRCRAFT", nullptr));
                return;
            }
            res.scenario = *s;
        }
        m.post(std::move(res));
    }

    void draw(Renderer2D& r, const UiTheme& t, const MenuSystem&) const override {
        drawScreenFrame(r, t, "CHALLENGES", list_.subtitle, "UP DOWN MOVE   A FLY   B BACK");
        const float x = r.centered(kContentX);
        drawList(r, t, x, kListTop, kContentW, kRowH, nav_, rows_);
        for (int i = 0; i < nav_.visibleRows(); ++i) {
            const int index = nav_.top() + i;
            const ChallengeItem& item = list_.items[static_cast<size_t>(index)];
            const float base = kListTop + static_cast<float>(i) * kRowH + kRowH * 0.5f + 5.0f;
            const Color dim = item.flyable ? t.dim : t.dim.withAlpha(0.7f);
            r.text(x + kLengthRight, base, item.length.c_str(), TextSize::M,
                   index == nav_.selected() ? t.accent : dim, HAlign::Right);
            r.text(x + kMedalRight, base, item.medalText.c_str(), TextSize::M,
                   item.flyable ? medalColor(item.medal, t.text) : dim, HAlign::Right);
        }
        r.line(x, kRuleY, x + kContentW, kRuleY, t.accent.withAlpha(0.5f));
        const ChallengeItem& item = list_.items[static_cast<size_t>(nav_.selected())];
        for (int i = 0; i < kChallengeBriefLines; ++i)
            r.text(x, kBriefY + static_cast<float>(i) * kBriefStepY, item.brief[i].c_str(),
                   TextSize::M, t.text);
        for (size_t i = 0; i < item.info.size() && i < kInfoLines; ++i)
            r.text(x, kInfoY + static_cast<float>(i) * kInfoStepY, item.info[i].c_str(),
                   TextSize::S, t.dim);
    }

private:
    ChallengeList list_;
    std::vector<ListRow> rows_;
    ListNav nav_;
};

}  // namespace

Color medalColor(Medal medal, const Color& none) {
    switch (medal) {
    case Medal::Gold: return {1.0f, 0.82f, 0.2f};
    case Medal::Silver: return {0.75f, 0.84f, 0.95f};
    case Medal::Bronze: return {0.86f, 0.54f, 0.3f};
    case Medal::None: break;
    }
    return none;
}

bool challengeFlyable(const MenuSystem& m, const Challenge& c) {
    const Scenario& s = c.scenario;
    const Airport* from = m.nav().findAirport(s.airportIdent);
    if (!from || !findRunway(*from, s.runwayIdent)) return false;
    if (!c.landAirport.empty()) {
        const Airport* goal = m.nav().findAirport(c.landAirport);
        if (!goal || (!c.landRunway.empty() && !findRunway(*goal, c.landRunway))) return false;
    }
    // With a plan the approach is at its destination, which the plan file names.
    return s.approachId.empty() || !s.planPath.empty() || approachTitleOf(m, s).has_value();
}

ChallengeList challengeList(const MenuSystem& m, const std::string& selectId) {
    const std::vector<Challenge> challenges = m.env().challengeDir.empty()
                                                  ? std::vector<Challenge>{}
                                                  : loadChallenges(m.env().challengeDir);
    const std::vector<ChallengeBest> results =
        m.env().challengeResultsPath.empty() ? std::vector<ChallengeBest>{}
                                             : readChallengeResults(m.env().challengeResultsPath);
    ChallengeList out;
    int medals = 0, gold = 0, wanted = -1, open = -1, first = -1;
    for (const Challenge& c : challenges) {
        const ChallengeItem item = challengeItem(m, c, findChallengeBest(results, c.id));
        const int index = static_cast<int>(out.items.size());
        if (item.medal != Medal::None) ++medals;
        if (item.medal == Medal::Gold) ++gold;
        if (item.flyable) {
            if (c.id == selectId) wanted = index;
            if (open < 0 && item.medal == Medal::None) open = index;
            if (first < 0) first = index;
        }
        out.items.push_back(item);
    }
    out.items.push_back(randomItem(m));
    const int last = static_cast<int>(out.items.size()) - 1;
    out.selected = wanted >= 0 ? wanted : open >= 0 ? open : first >= 0 ? first : last;
    char b[64];
    std::snprintf(b, sizeof b, "%d OF %zu MEDALS   %d GOLD", medals, challenges.size(), gold);
    out.subtitle = challenges.empty() ? "NO CHALLENGES INSTALLED" : b;
    return out;
}

std::unique_ptr<Screen> makeChallengeScreen(const MenuSystem& menu, const std::string& selectId) {
    return std::make_unique<ChallengeScreen>(menu, selectId);
}

}  // namespace fsim
