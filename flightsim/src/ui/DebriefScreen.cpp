// U1: the debrief after a landing or a crash, in the pause menu's panel style so that the flight
// stays visible: the five parts of the score with a hint for the worst one, or the crash reason,
// then the flight time, the best score here so far and FLY IT AGAIN. The log is read once, when
// the screen opens. U6: a challenge adds its medal line, shows the challenge's best and leads to
// the next one or back to the list.
#include <algorithm>
#include <cctype>

#include "app/FlightLog.h"
#include "ui/MenuScreens.h"
#include "ui/UiPainter.h"

namespace fsim {
namespace {

using namespace debrieflayout;

constexpr float kRowStepY = 24.0f;  // the five parts
constexpr float kListRowH = 30.0f;  // the choices
constexpr float kListInsetX = 110.0f;
constexpr float kMedalRowH = 24.0f;  // U6: a challenge's medal line

std::string upperCopy(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::string gradeText(int total) {
    return std::string(1, landingGrade(total)) + " " + std::to_string(total);
}

// U6: the challenge after this one that the pack can fly, in the list's order.
std::optional<Scenario> nextChallenge(const MenuSystem& m, const Challenge& now) {
    if (m.env().challengeDir.empty()) return std::nullopt;
    for (const Challenge& c : loadChallenges(m.env().challengeDir)) {
        const bool later = c.order != now.order ? c.order > now.order : c.id > now.id;
        if (later && challengeFlyable(m, c)) return c.scenario;
    }
    return std::nullopt;
}

// U6: "NEW BEST, WAS 84", "BEST 92 GOLD", or "TRY 3" while never passed.
std::string challengeBestText(const ChallengeNews& n) {
    if (n.newBest)
        return n.before.score < 0 ? std::string("FIRST PASS")
                                  : "NEW BEST, WAS " + std::to_string(n.before.score);
    if (n.now.score < 0) return "TRY " + std::to_string(n.now.tries);
    std::string out = "BEST " + std::to_string(n.now.score);
    if (n.now.medal != Medal::None) out += std::string(" ") + medalLabel(n.now.medal);
    return out;
}

enum class Choice { Again, Continue, NewFlight, Menu, Next, Challenges };

class DebriefScreen : public Screen {
public:
    DebriefScreen(const MenuSystem& m, const LandingDebrief& d)
        : text_(debriefText(d, m.env().flightLogPath)), crashed_(d.landing.crashed) {
        choices_ = {Choice::Again, Choice::Continue, Choice::NewFlight, Choice::Menu};
        if (crashed_) choices_.erase(choices_.begin() + 1);  // nothing to fly on with
        if (d.challenge) {                                   // U6
            challengeId_ = d.challenge->challenge.id;
            next_ = nextChallenge(m, d.challenge->challenge);
            choices_ = {Choice::Again, Choice::Challenges, Choice::Menu};
            if (next_) choices_.insert(choices_.begin() + 1, Choice::Next);
        }
        nav_ = ListNav(static_cast<int>(choices_.size()), static_cast<int>(choices_.size()));
    }
    ScreenId id() const override { return ScreenId::Debrief; }

    void update(const MenuInput& in, MenuSystem& m) override {
        if (frames_ < kGuardFrames) {  // the pilot is still on the brakes (B)
            ++frames_;
            return;
        }
        nav_.handle(in);
        if (in.back || in.start) {
            if (!challengeId_.empty())
                openChallenges(m);
            else if (crashed_)
                m.replaceTop(makePauseScreen(m));
            else
                post(m, MenuAction::ResumeFlight);
            return;
        }
        if (!in.accept) return;
        switch (choices_[static_cast<size_t>(nav_.selected())]) {
        case Choice::Again: post(m, MenuAction::RestartFlight); break;  // no question
        case Choice::Continue: post(m, MenuAction::ResumeFlight); break;
        case Choice::NewFlight: m.push(makeSetupScreen()); break;
        case Choice::Menu:  // no question: a landed flight can be resumed, a crashed one is over
            m.clearStack();
            m.push(makeMainScreen(m));
            break;
        case Choice::Next: {  // U6
            MenuResult res;
            res.action = MenuAction::StartFlight;
            res.scenario = *next_;
            m.post(std::move(res));
            break;
        }
        case Choice::Challenges: openChallenges(m); break;
        }
    }

    void draw(Renderer2D& r, const UiTheme& t, const MenuSystem&) const override {
        const float rowsH = static_cast<float>(text_.rows.size()) * kRowStepY;
        const float listH = static_cast<float>(choices_.size()) * kListRowH;
        const float medalH = text_.medalLine.empty() ? 0.0f : kMedalRowH;  // U6
        const float height = 84.0f + medalH + rowsH + 28.0f + 24.0f + 12.0f + listH + 34.0f;
        float px = 0, py = 0;
        drawPanelFrame(r, t, kPanelW, height, text_.title, px, py);
        const float cx = r.centerX(), left = px + kMarginX, right = px + kPanelW - kMarginX;
        r.text(cx, py + 54, text_.subtitle.c_str(), TextSize::S, t.dim, HAlign::Center);
        if (medalH > 0) {  // U6
            const Color c = text_.failed ? t.warn : medalColor(text_.medal, t.accent);
            r.text(cx, py + 80, text_.medalLine.c_str(), TextSize::M, c, HAlign::Center);
        }
        float y = py + 84 + medalH;
        for (const DebriefRow& row : text_.rows) {
            r.text(left, y, row.label.c_str(), TextSize::M, row.worst ? t.warn : t.dim);
            r.text(px + kValueX, y, row.value.c_str(), TextSize::M, row.worst ? t.warn : t.text);
            r.text(right, y, row.points.c_str(), TextSize::M, row.worst ? t.warn : t.text,
                   HAlign::Right);
            y += kRowStepY;
        }
        y += 6;
        r.text(cx, y, text_.note.c_str(), TextSize::M, text_.noteWarn ? t.warn : t.accent,
               HAlign::Center);
        y += 28;
        r.text(left, y, text_.time.c_str(), TextSize::M, t.text);
        r.text(right, y, text_.best.c_str(), TextSize::M, t.accent, HAlign::Right);
        y += 12;
        r.line(px + 12, y, px + kPanelW - 12, y, t.accent.withAlpha(0.5f));
        y += 8;
        std::vector<ListRow> rows;
        for (const Choice c : choices_) rows.push_back({label(c), ""});
        drawList(r, t, px + kListInsetX, y, kPanelW - 2 * kListInsetX, kListRowH, nav_, rows);
        const char* footer = !challengeId_.empty() ? "A SELECT   B CHALLENGES"
                             : crashed_            ? "A SELECT   B PAUSE MENU"
                                                   : "A SELECT   B CONTINUE";
        r.text(cx, y + listH + 18, footer, TextSize::S, t.dim, HAlign::Center);
    }

private:
    static const char* label(Choice c) {
        switch (c) {
        case Choice::Again: return "FLY IT AGAIN";
        case Choice::Continue: return "CONTINUE";
        case Choice::NewFlight: return "NEW FLIGHT";
        case Choice::Menu: return "QUIT TO MENU";
        case Choice::Next: return "NEXT CHALLENGE";  // U6
        case Choice::Challenges: return "CHALLENGES";
        }
        return "";
    }
    void openChallenges(MenuSystem& m) const {  // U6: the list, with this one selected
        m.clearStack();
        m.push(makeMainScreen(m));
        m.push(makeChallengeScreen(m, challengeId_));
    }
    static void post(MenuSystem& m, MenuAction action) {
        MenuResult res;
        res.action = action;
        m.post(std::move(res));
    }

    DebriefText text_;
    bool crashed_;
    std::vector<Choice> choices_;
    std::string challengeId_;  // U6: empty: not a challenge
    std::optional<Scenario> next_;
    ListNav nav_;
    int frames_ = 0;
};

}  // namespace

DebriefText debriefText(const LandingDebrief& d, const std::string& flightLogPath) {
    const LandingScore& l = d.landing;
    const LandingContact& c = l.contact;
    const bool onRunway = l.measured && c.onRunway;
    DebriefText out;
    out.title = l.crashed ? std::string("CRASHED")
                          : std::string("LANDING  ") + l.grade + " " + std::to_string(l.total);
    if (onRunway) out.subtitle = c.airportIdent + " " + c.runwayIdent + "   ";
    out.subtitle += fitText(upperCopy(d.aircraftId), 24);
    if (l.bounced && !l.crashed) out.subtitle += "   BOUNCED";
    if (l.measured) {
        const LandingPart worst = worstLandingPart(l);
        for (int i = 0; i < kLandingPartCount; ++i) {
            const LandingPart part = static_cast<LandingPart>(i);
            DebriefRow row{landingPartLabel(part), landingPartValue(l, part), "", false};
            if (!l.crashed) {
                const int max = landingMaxPoints(part);
                row.points = std::to_string(l.points[i]) + "/" + std::to_string(max);
                row.worst = part == worst && l.points[i] < max;
            }
            out.rows.push_back(std::move(row));
        }
    }
    const int noteChars =
        static_cast<int>((kPanelW - 2 * kMarginX) / StrokeFont::advancePx(TextSize::M));
    out.note = fitText(l.crashed ? upperCopy(d.crashReason) : landingHint(l), noteChars);
    out.noteWarn = l.crashed || std::any_of(out.rows.begin(), out.rows.end(),
                                            [](const DebriefRow& r) { return r.worst; });
    out.time = "FLIGHT TIME " + formatHoursMinutes(d.flightS);
    if (d.challenge) {  // U6
        const ChallengeDebrief& c = *d.challenge;
        const int subtitleChars =
            static_cast<int>((kPanelW - 2 * kMarginX) / StrokeFont::advancePx(TextSize::S));
        out.subtitle =
            fitText(upperCopy(c.challenge.title), kChallengeTitleChars) + "   " + out.subtitle;
        out.subtitle = fitText(out.subtitle, subtitleChars);
        out.medalLine = challengeVerdict(c);
        out.medal = c.result.medal;
        out.failed = c.result.outcome != ChallengeOutcome::Passed;
        out.best = challengeBestText(c.news);
    } else if (onRunway && !flightLogPath.empty()) {
        // The present flight is not in the log yet, except after a crash, which does not count.
        const int best =
            bestLandingScore(flightLogPath, c.airportIdent, c.runwayIdent, d.aircraftId);
        if (l.crashed)
            out.best = best < 0 ? "" : "BEST HERE " + gradeText(best);
        else if (best < 0)
            out.best = "FIRST SCORE HERE";
        else if (l.total > best)
            out.best = "NEW BEST, WAS " + gradeText(best);
        else
            out.best = "BEST HERE " + gradeText(best);
    }
    return out;
}

std::unique_ptr<Screen> makeDebriefScreen(const MenuSystem& menu, const LandingDebrief& d) {
    return std::make_unique<DebriefScreen>(menu, d);
}

}  // namespace fsim
