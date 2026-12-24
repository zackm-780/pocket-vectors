#pragma once
// A6: what must hold for aircraft on the ground, worked out from the airport's own data and from
// the poses alone, after every tick. It shares no geometry with GroundFlow.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "core/Units.h"
#include "traffic/Collision.h"
#include "traffic/GroundFlow.h"
#include "world/TaxiwayGeometry.h"

namespace fsim::traffic::test {

constexpr long kPlayerSeenTicks = 80;  // 8 s: by then whoever it stands in front of has braked
constexpr double kPlayerClearM = 4.5;  // between the circles

struct GroundCraft {  // one aircraft as the checker is told of it
    std::uint32_t id = 0;
    TrafficPose pose;
    AircraftShape shape;
    double spanM = 0;
    // Of the driven ones; the others are parked or obstacles.
    bool moving = false;
    GroundWait wait = GroundWait::None;
    std::uint32_t waitsFor = 0;
    double standsS = 0;
    bool done = false;          // at the end of its way
    std::uint16_t mayBeOn = 0;  // runways (bits) it has been let onto or is leaving
};

enum class GroundRule { Overlap, TooNearPlayer, Jump, TooFast, Spin, Deadlock, OnStrip, Count };
inline const char* groundRuleName(GroundRule r) {
    constexpr const char* kNames[] = {"overlap",
                                      "driving at a player who stands",
                                      "jump",
                                      "over 16 kt off the runway",
                                      "heading jump",
                                      "deadlock",
                                      "on a strip without release"};
    return kNames[static_cast<int>(r)];
}

class GroundChecker {
public:
    explicit GroundChecker(const Airport& airport) : frame_(airport.latDeg, airport.lonDeg) {
        for (const Runway& r : airport.runways) {
            const world::Pt2 a = frame_.toLocal({r.startLatDeg, r.startLonDeg});
            const world::Pt2 b = frame_.toLocal({r.endLatDeg, r.endLonDeg});
            const double lenM = std::hypot(b.eM - a.eM, b.nM - a.nM);
            strips_.push_back(
                {a, (b.eM - a.eM) / lenM, (b.nM - a.nM) / lenM, lenM, 0.5 * ftToM(r.widthFt)});
        }
    }

    // All the aircraft there are, and the player (null: none) with its size.
    void tick(const std::vector<GroundCraft>& now, const PlayerView* player,
              const AircraftShape& playerShape) {
        ++tick_;
        std::map<std::uint32_t, const GroundCraft*> byId;
        for (const GroundCraft& c : now) byId[c.id] = &c;
        for (std::size_t i = 0; i < now.size(); ++i) {
            const GroundCraft& a = now[i];
            const auto was = last_.find(a.id);
            const TrafficPose prev = was == last_.end() ? a.pose : was->second.pose;
            if (a.moving) one(a, prev, byId);
            for (std::size_t j = i + 1; j < now.size(); ++j) {
                const GroundCraft& b = now[j];
                if (!a.moving && !b.moving) continue;
                const auto other = last_.find(b.id);
                const TrafficPose bPrev = other == last_.end() ? b.pose : other->second.pose;
                if (sweptHit(prev, a.pose, bPrev, b.pose, a.shape, b.shape))
                    find(GroundRule::Overlap, a.id, b.id);
            }
            if (player && player->onGround && a.moving) near(a, prev, *player, playerShape);
        }
        last_.clear();
        for (const GroundCraft& c : now) last_[c.id] = c;
    }

    long count(GroundRule r) const { return counts_[static_cast<std::size_t>(r)]; }
    long total() const {
        long n = 0;
        for (const long c : counts_) n += c;
        return n;
    }
    std::string report() const {
        std::string out;
        for (int r = 0; r < static_cast<int>(GroundRule::Count); ++r)
            if (counts_[static_cast<std::size_t>(r)])
                out += std::string(groundRuleName(static_cast<GroundRule>(r))) + " x" +
                       std::to_string(counts_[static_cast<std::size_t>(r)]) +
                       " (first: " + first_[static_cast<std::size_t>(r)] + "); ";
        return out;
    }

private:
    struct Strip {
        world::Pt2 start;
        double dirE, dirN, lenM, halfWidthM;
    };

    world::Pt2 local(const TrafficPose& p) const { return frame_.toLocal({p.latDeg, p.lonDeg}); }
    // The pavement, 15 m beside it and 60 m past its ends, less half a metre.
    bool onStrip(const Strip& s, const world::Pt2& p) const {
        const double e = p.eM - s.start.eM, n = p.nM - s.start.nM;
        const double alongM = e * s.dirE + n * s.dirN;
        return alongM > -59.5 && alongM < s.lenM + 59.5 &&
               std::fabs(e * s.dirN - n * s.dirE) < s.halfWidthM + 14.5;
    }
    void find(GroundRule r, std::uint32_t id, std::uint32_t other) {
        const std::size_t k = static_cast<std::size_t>(r);
        if (counts_[k]++ != 0) return;
        char text[96];
        std::snprintf(text, sizeof text, "tick %ld, id %u, %u", tick_, id, other);
        first_[k] = text;
    }

    void one(const GroundCraft& a, const TrafficPose& prev,
             const std::map<std::uint32_t, const GroundCraft*>& byId) {
        const world::Pt2 at = local(a.pose), from = local(prev);
        const double movedM = std::hypot(at.eM - from.eM, at.nM - from.nM);
        const double mps = ktToMps(std::max(a.pose.gsKt, prev.gsKt));
        if (movedM > 1.5 * mps * kTrafficTickS + 0.5) find(GroundRule::Jump, a.id, 0);
        if (std::fabs(wrapPi(a.pose.headingTrueRad - prev.headingTrueRad)) >
            degToRad(25) * kTrafficTickS + 1e-4)
            find(GroundRule::Spin, a.id, 0);
        bool runway = false;
        for (std::size_t i = 0; i < strips_.size(); ++i) {
            if (!onStrip(strips_[i], at)) continue;
            runway = true;
            if ((a.mayBeOn >> i & 1u) == 0) find(GroundRule::OnStrip, a.id, 0);
        }
        if (!runway && a.pose.gsKt > 16) find(GroundRule::TooFast, a.id, 0);
        // Whom it waits for, and whom that one waits for, to the end.
        if (a.standsS <= 30 || a.done) return;
        const GroundCraft* c = &a;
        for (std::size_t k = 0; k <= byId.size(); ++k) {
            if (!c->moving || c->done || c->pose.gsKt > 0.1f || c->wait == GroundWait::Released ||
                c->wait == GroundWait::Player || c->wait == GroundWait::Obstacle)
                return;
            const auto next = byId.find(c->waitsFor);
            if (c->wait != GroundWait::Traffic || next == byId.end()) break;
            c = next->second;
        }
        find(GroundRule::Deadlock, a.id, a.waitsFor);
    }

    // It runs into the player who stands, or drives at one who has stood in front of it, within
    // its lateral reach, for 8 s: to a stop inside the gap, or on until their circles all but meet.
    void near(const GroundCraft& a, const TrafficPose& prev, const PlayerView& player,
              const AircraftShape& playerShape) {
        const TrafficPose p = poseOf(player);
        const world::Pt2 at = local(a.pose), was = local(prev), them = local(p);
        // A player who taxies into one is not its fault, nor is what is left of that and the 3 s
        // it takes to brake for one who has just stopped there.
        if (player.gsKt > 0.5f) playerMovedTick_ = tick_;
        const bool hit = sweptHit(prev, a.pose, p, p, a.shape, playerShape);
        if (!hit)
            excused_.erase(a.id);
        else if (tick_ - playerMovedTick_ <= 30)
            excused_.insert(a.id);
        if (player.gsKt > 0.5f) {
            approached_.erase(a.id);
            return;
        }
        const bool moves = std::hypot(at.eM - was.eM, at.nM - was.nM) > 0.01;
        if (hit && moves && excused_.count(a.id) == 0) find(GroundRule::Overlap, a.id, 0);
        const double e = them.eM - at.eM, n = them.nM - at.nM;
        const double apartM = std::hypot(e, n);
        const double aheadM =
            e * std::sin(a.pose.headingTrueRad) + n * std::cos(a.pose.headingTrueRad);
        const double asideM =
            e * std::cos(a.pose.headingTrueRad) - n * std::sin(a.pose.headingTrueRad);
        const bool inFront = aheadM > 0 && std::fabs(asideM) < 0.5 * (a.spanM + player.wingspanM);
        const bool seen = tick_ - playerMovedTick_ >= kPlayerSeenTicks;
        const bool toward = apartM < std::hypot(them.eM - was.eM, them.nM - was.nM) - 1e-3;
        if (toward) approached_.insert(a.id);
        const double circlesM =
            0.5 * std::max<double>(a.spanM, a.shape.lengthM) + 0.5 * player.wingspanM;
        if (seen && inFront && toward && apartM - circlesM < kPlayerClearM)
            find(GroundRule::TooNearPlayer, a.id, 0);
        // It has come to a stand: after driving at the player, not where the player found it.
        if (a.pose.gsKt > 0.1f || approached_.erase(a.id) == 0) return;
        if (seen && inFront && !a.done && apartM < kPlayerGapM - 2)
            find(GroundRule::TooNearPlayer, a.id, 0);
    }

    world::LocalFrame frame_;
    std::vector<Strip> strips_;
    std::map<std::uint32_t, GroundCraft> last_;
    std::set<std::uint32_t> approached_;  // have driven toward the standing player since last still
    std::set<std::uint32_t> excused_;     // overlaps with the player that the player made
    long playerMovedTick_ = -1000;
    std::array<long, static_cast<std::size_t>(GroundRule::Count)> counts_{};
    std::array<std::string, static_cast<std::size_t>(GroundRule::Count)> first_;
    long tick_ = 0;
};

}  // namespace fsim::traffic::test
