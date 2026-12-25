// A5: the runway book and the runway in use (TRAFFIC.md section 7).
#include "traffic/RunwayBook.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;

namespace {

using D = PlayerDoing;
using R = RunwayRole;
using W = BookReason;

constexpr double kNowS = 1000, kNm = 1852;

// Runways 0 (to the east) and 1, their parallels 2 and 3 to the north, 4 and 5 across 0 and 1.
struct Field {
    Airport airport;
    FieldRunways rw;
    RunwayBook book;

    explicit Field(double apartFt = 3000, float secondFt = 8000, bool secondHard = true) {
        airport.latDeg = 45;
        airport.lonDeg = -122;
        test::addRunway(airport, 90, 8000, true);
        test::addRunway(airport, 90, secondFt, secondHard);
        test::addRunway(airport, 30, 6000, true);
        const double dLatDeg = apartFt * 0.3048 / (kEarthRadiusM * kRadPerDeg);
        for (std::size_t i = 2; i < 4; ++i) {
            Runway& r = airport.runways[i];
            r.thrLatDeg += dLatDeg;
            r.startLatDeg += dLatDeg;
            r.endLatDeg += dLatDeg;
        }
        rw.build(airport);
        book.reset(&rw);
    }
    PlayerView at(int runway, double alongM, double rightM, double gsKt = 0, bool ground = true) {
        PlayerView v;
        const LatLon p = rw.at(runway, alongM, rightM);
        v.latDeg = p.latDeg;
        v.lonDeg = p.lonDeg;
        v.gsKt = static_cast<float>(gsKt);
        v.onGround = ground;
        v.wingspanM = 11;
        v.trackTrueRad = v.headingTrueRad = static_cast<float>(rw[runway].courseTrueRad);
        return v;
    }
    void player(D doing, int runway, const PlayerView& v, double etaS = 0, double sinceS = kNowS) {
        book.setPlayer({doing, runway, etaS, sinceS}, v, kNowS);
    }
};

BookEntry arrival(std::uint32_t id, int runway, double etaS, double distNm = 8) {
    return {id, runway, R::Final, etaS, etaS + 40, 0, false, 0, false, distNm};
}
BookEntry departure(std::uint32_t id, int runway, double sinceS, double aheadFt = 7000) {
    return {id, runway, R::Departing, 0, sinceS + 40, sinceS, false, aheadFt, aheadFt > 4000};
}

void expect(const BookAnswer& a, W why, double notBeforeS = 0) {
    CHECK(a.why == why);
    CHECK(a.yes == (why == W::None));
    if (notBeforeS > 0) CHECK(a.notBeforeS == doctest::Approx(notBeforeS));
}

}  // namespace

TEST_CASE("runway book: time between landings") {
    Field f;
    CHECK(f.book.add(arrival(1, 0, 1200)));
    expect(f.book.slotFree(arrival(2, 0, 1289), kNowS), W::Gap, 1290);
    expect(f.book.slotFree(arrival(2, 1, 1290), kNowS), W::None);
    expect(f.book.slotFree(arrival(2, 0, 1110), kNowS), W::None);
    expect(f.book.slotFree(arrival(2, 0, 1111), kNowS), W::Gap, 1290);
    BookEntry slow = arrival(1, 0, 1200);
    slow.clearS = 1320, slow.heavy = true;
    CHECK(f.book.update(slow));
    expect(f.book.slotFree(arrival(2, 0, 1319), kNowS), W::Occupied, 1320);
    slow.clearS = 1250;
    CHECK(f.book.update(slow));
    expect(f.book.slotFree(arrival(2, 0, 1319), kNowS), W::Gap, 1320);

    CHECK_FALSE(f.book.add(arrival(1, 4, 2000)));  // twice
    CHECK_FALSE(f.book.add(arrival(2, 0, 1300)));
    CHECK(f.book.add(arrival(2, 0, 1400)));
    CHECK_FALSE(f.book.update(arrival(2, 0, 1300)));
    CHECK(f.book.find(2)->etaS == 1400);
    CHECK(f.book.number(1) == 1);
    CHECK(f.book.number(2) == 2);
    CHECK(f.book.check() == nullptr);
    CHECK(f.book.observe(arrival(2, 0, 1300)));  // it is where it is: the answer says so
    CHECK(f.book.check() != nullptr);
    expect(f.book.mayLand(2, kNowS), W::Gap, 1320);
    f.book.remove(1);
    expect(f.book.mayLand(2, kNowS), W::None);
    CHECK(f.book.count() == 1);

    // Two that have slid too close: the one in front lands, the follower is told no.
    CHECK(f.book.add(arrival(1, 0, 1100)));
    CHECK(f.book.observe(arrival(2, 0, 1189)));
    expect(f.book.mayLand(1, kNowS), W::None);
    expect(f.book.mayLand(2, kNowS), W::Gap, 1190);
    expect(f.book.slotFree(*f.book.find(1), kNowS), W::Gap, 1279);  // a plan looks both ways
    CHECK(f.book.observe(arrival(2, 0, 1100)));                     // a tie: the lower id leads
    expect(f.book.mayLand(1, kNowS), W::None);
    CHECK_FALSE(f.book.mayLand(2, kNowS).yes);
}

TEST_CASE("runway book: takeoffs") {
    Field f;
    CHECK(f.book.add(departure(1, 0, 950)));
    expect(f.book.mayTakeOff(departure(2, 0, 0), kNowS, 40), W::Gap, 1010);
    BookEntry heavy = departure(1, 0, 950);
    heavy.heavy = true;
    CHECK(f.book.update(heavy));
    expect(f.book.mayTakeOff(departure(2, 0, 0), kNowS, 40), W::Gap, 1070);
    CHECK(f.book.update(departure(1, 0, 900, 3000)));  // not yet 6,000 ft ahead
    expect(f.book.mayTakeOff(departure(2, 0, 0), kNowS, 40), W::Occupied);
    CHECK_FALSE(f.book.add(departure(2, 0, kNowS, 0)));
    f.book.prune(2000);
    CHECK(f.book.count() == 1);
    CHECK(f.book.update(departure(1, 0, 900)));
    expect(f.book.mayTakeOff(departure(2, 0, 0), kNowS, 40), W::None);
    f.book.prune(kNowS);
    CHECK(f.book.count() == 0);

    // In front of an arrival: 2.5 NM out at least, and off the runway before it is there.
    CHECK(f.book.add(arrival(3, 0, 1090, 2.4)));
    BookEntry mine = departure(4, 0, kNowS, 0);
    mine.role = R::HoldShort;
    CHECK(f.book.add(mine));
    expect(f.book.mayTakeOff(4, kNowS, 40), W::ArrivalClose, 1130);
    mine.role = R::OnRunway;
    CHECK_FALSE(f.book.update(mine));
    CHECK(f.book.update(arrival(3, 0, 1090, 3)));
    expect(f.book.mayTakeOff(4, kNowS, 91), W::ArrivalClose);
    expect(f.book.mayTakeOff(4, kNowS, 40), W::None);
    CHECK(f.book.update(mine));
    CHECK(f.book.finalBusy());
}

TEST_CASE("runway book: crossing runways and parallels") {
    const struct {
        double apartFt;
        int runway;
        bool free;
    } cases[] = {
        {2400, 2, false}, {2400, 3, false}, {2600, 2, true}, {2600, 1, false}, {2600, 4, false}};
    for (const auto& c : cases) {
        CAPTURE(c.apartFt);
        CAPTURE(c.runway);
        Field f(c.apartFt);
        BookEntry on = arrival(1, 0, kNowS);
        on.role = R::OnRunway;
        CHECK(f.book.add(on));
        CHECK(f.book.add(arrival(2, c.runway, 1030)) == c.free);
    }
}

TEST_CASE("runway book: what the player's state allows") {
    struct Case {
        const char* what;
        D doing;
        double alongM, rightM, gsKt;
        bool ground;
        double sinceS, etaS;  // of the player
        double landS;         // an arrival's ETA on runway 0, and the answer
        W land;
        double rollS;  // a takeoff's, and the answer
        W takeoff;
    };
    const Case cases[] = {
        {"passing", D::Passing, -9000, 4000, 90, false, 990, 0, 1001, W::None, 40, W::None},
        {"taxiing", D::Holding, 1000, 500, 8, true, 990, 0, 1001, W::None, 40, W::None},
        {"on it", D::OnRunway, 500, 0, 0, true, 990, 0, 1059, W::PlayerOnRunway, 40,
         W::PlayerOnRunway},
        {"61 s away", D::OnRunway, 500, 0, 0, true, 990, 0, 1061, W::None, 40, W::PlayerOnRunway},
        {"long on it", D::OnRunway, 500, 0, 0, true, 939, 0, 1149, W::PlayerOnRunway, 40,
         W::PlayerOnRunway},
        {"151 s away", D::OnRunway, 500, 0, 0, true, 939, 0, 1151, W::None, 40, W::PlayerOnRunway},
        {"rolling", D::Departing, 500, 0, 60, true, 990, 0, 1059, W::PlayerDeparting, 40,
         W::PlayerDeparting},
        {"just off", D::Departing, 1000, 0, 80, false, 990, 0, 1059, W::PlayerDeparting, 40,
         W::PlayerDeparting},
        {"6,000 ft ahead", D::Departing, 1900, 0, 80, false, 990, 0, 1001, W::None, 40,
         W::PlayerDeparting},
        {"and a minute on", D::Departing, 1900, 0, 80, false, 940, 0, 1001, W::None, 40, W::None},
        {"75 s ahead", D::Arriving, -9000, 0, 90, false, 990, 1200, 1125, W::None, 170, W::None},
        {"74 s ahead", D::Arriving, -9000, 0, 90, false, 990, 1200, 1126, W::PlayerArriving, 171,
         W::PlayerArriving},
        {"89 s behind", D::Arriving, -9000, 0, 90, false, 990, 1200, 1289, W::PlayerArriving, 40,
         W::None},
        {"90 s behind", D::Arriving, -9000, 0, 90, false, 990, 1200, 1290, W::None, 40, W::None},
        // 1,852 m from the threshold at 90 kt: 40 s
        {"in the pattern", D::InPattern, -kNm, 0, 90, false, 990, 0, 1001, W::None, 9, W::None},
        {"and close", D::InPattern, -kNm, 0, 90, false, 990, 0, 1001, W::None, 11,
         W::PlayerArriving},
    };
    for (const Case& c : cases) {
        INFO(std::string(c.what));
        Field f;
        f.player(c.doing, c.rightM != 0 || c.doing == D::InPattern ? -1 : 0,
                 f.at(0, c.alongM, c.rightM, c.gsKt, c.ground), c.etaS, c.sinceS);
        expect(f.book.slotFree(arrival(1, 0, c.landS), kNowS), c.land);
        expect(f.book.mayTakeOff(departure(2, 0, 0), kNowS, c.rollS), c.takeoff);
    }
}

TEST_CASE("runway book: in front of and behind the player's arrival") {
    Field f;
    PlayerView v = f.at(0, -9000, 0, 90, false);
    f.player(D::Arriving, 0, v, 1200);
    expect(f.book.slotFree(arrival(1, 1, 1080), kNowS), W::None);  // head on: 120 s
    expect(f.book.slotFree(arrival(1, 1, 1081), kNowS), W::PlayerArriving, 1290);
    BookEntry slow = arrival(1, 0, 1111);
    slow.clearS = slow.etaS + 60;  // 30 s of spare: 90 s ahead
    expect(f.book.slotFree(slow, kNowS), W::PlayerArriving, 1290);
    CHECK(f.book.add(arrival(2, 0, 1100)));
    CHECK(f.book.add(arrival(3, 0, 1300)));
    CHECK(f.book.number(2) == 1);
    CHECK(f.book.number(kPlayerId) == 2);
    CHECK(f.book.number(3) == 3);
    v.wingspanM = 60;
    f.player(D::Arriving, 0, v, 1200);
    expect(f.book.slotFree(arrival(1, 0, 1319), kNowS), W::PlayerArriving, 1390);
}

TEST_CASE("runway book: a slot for the player who holds short") {
    Field f;
    CHECK(f.book.add({1, 0, R::Final, 1000, 1040, 0, false, 0, false, 1.5}));
    CHECK(f.book.add(arrival(2, 0, 1090, 4)));
    f.player(D::Holding, 0, f.at(0, 30, 80));
    expect(f.book.mayLand(1, kNowS), W::None);  // inside 2 NM: it lands
    expect(f.book.mayLand(2, kNowS), W::PlayerWaiting, 1130);
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 41), W::PlayerWaiting);
    f.book.remove(1);
    f.book.remove(2);
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 39), W::None);
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 41), W::PlayerWaiting, 1130);
    expect(f.book.slotFree(arrival(2, 0, 1130), kNowS), W::None);
    // The next one 180 s after that: 1310 to 1400.
    expect(f.book.slotFree(arrival(2, 0, 1259), kNowS), W::None);
    expect(f.book.slotFree(arrival(2, 0, 1270), kNowS), W::PlayerWaiting, 1400);
    f.player(D::Passing, -1, f.at(0, 30, 500));
    expect(f.book.slotFree(arrival(2, 0, 1090), kNowS), W::None);
}

TEST_CASE("runway book: the runway in use") {
    Field f(3000, 4000);  // the parallel is too short to count
    PlayerIntent intent;
    const auto use = [&](double fromDeg, double kt, double nowS, int current = -1) {
        return chooseRunway(f.rw, intent, fromDeg, kt, nowS, current);
    };
    CHECK(use(270, 10, 0) == 1);
    CHECK(use(90, 10, 0) == 0);
    CHECK(use(30, 20, 0) == 4);  // most headwind among the long ones
    CHECK(use(270, 4, 0) == 0);  // calm: the longest
    CHECK(use(270, 4, 0, 1) == 1);
    CHECK(use(0, 10, 0, 1) == 4);
    CHECK(chooseRunway(Field(3000, 8000, false).rw, intent, 90, 0, 0, 2) == 0);  // never grass

    PlayerView v = f.at(1, -5000, 0, 100, false);
    v.altMslFt = 900;
    intent.update(f.rw, v, 0);
    CHECK(use(90, 10, 0) == 1);  // the player's approach beats the wind
    intent.reset();
    v = f.at(1, 500, 0, 90, false);
    v.altMslFt = 60, v.vsFpm = 700;
    for (int i = 0; i <= 50; ++i) intent.update(f.rw, v, i * 0.1);
    v = f.at(1, 9000, 9000, 90, false);
    for (int i = 51; i <= 700; ++i) intent.update(f.rw, v, i * 0.1);
    CHECK(intent.seen().doing == D::Passing);
    CHECK(use(90, 10, 184) == 1);  // took off from it within 3 minutes
    CHECK(use(90, 10, 186) == 0);
}

// Traffic comes and goes at random and the player jumps in anywhere, in any state.
TEST_CASE("runway book: random commands never break it") {
    Field f(2000);
    TrafficRng rng(5);
    const auto pick = [&](int n) { return std::min(n - 1, static_cast<int>(rng.uniform(0, n))); };
    PlayerSeen seen;
    int broken = 0, taken = 0, refused = 0, lands = 0, takeoffs = 0;
    double nowS = kNowS;
    for (int step = 0; step < 6000; ++step) {
        nowS += rng.uniform(0, 8);
        const std::uint32_t id = static_cast<std::uint32_t>(1 + pick(20));
        BookEntry e = arrival(id, pick(6), nowS + rng.uniform(0, 900), rng.uniform(0, 12));
        e.role = static_cast<R>(pick(4));
        e.heavy = pick(4) == 0;
        if (e.role != R::Final) {
            e.etaS = pick(2) ? 0 : nowS - rng.uniform(0, 40);
            e.sinceS = nowS - rng.uniform(0, 150);
            e.clearS = nowS + rng.uniform(0, 60);
            e.airborne = pick(2) == 0;
            e.aheadFt = rng.uniform(0, 9000);
        }
        const int command = pick(10);
        if (command == 0) {
            seen = {static_cast<D>(pick(6)), pick(6), nowS + rng.uniform(0, 300),
                    nowS - rng.uniform(0, 90)};
            f.book.setPlayer(seen, f.at(seen.runway, rng.uniform(-9000, 2400), 0, 90, pick(2) == 0),
                             nowS);
        } else if (command < 3) {
            f.book.remove(id);
        } else if (command == 3) {
            f.book.prune(nowS);
        } else {
            (f.book.find(id) ? f.book.update(e) : f.book.add(e)) ? ++taken : ++refused;
        }
        broken += f.book.check() != nullptr;

        // The rules once more, worked out here.
        const auto on = [&](const BookEntry& a) {
            const double farFt = std::min(6000.0, 8000.0 - (a.runway >= 4 ? 2000 : 0));
            return a.role == R::OnRunway ||
                   (a.role == R::Departing && !(a.airborne && a.aheadFt > farFt + 0.5));
        };
        const BookAnswer land = f.book.slotFree(e, nowS);
        const double rollS = rng.uniform(20, 60);
        const BookAnswer off = f.book.mayTakeOff(e, nowS, rollS);
        lands += land.yes, takeoffs += off.yes;
        broken += !land.yes && land.notBeforeS < e.etaS;
        const bool here = seen.runway >= 0 && f.rw.conflict(e.runway, seen.runway);
        if (here && seen.doing == D::OnRunway)
            broken += off.yes || (land.yes && e.etaS < nowS + 60);
        if (here && seen.doing == D::Arriving) {
            broken += off.yes && nowS + rollS > seen.etaS - 30;
            broken += land.yes && e.etaS + 75 > seen.etaS && e.etaS < seen.etaS + 90;
        }
        for (std::uint32_t i = 1; i <= 20; ++i) {
            const BookEntry* o = f.book.find(i);
            if (!o || i == id || !f.rw.conflict(e.runway, o->runway)) continue;
            const double gapS = o->heavy ? 120 : 90;
            if (land.yes && o->role == R::Final)
                broken += e.etaS >= o->etaS ? e.etaS < o->etaS + gapS : o->etaS < e.etaS + 90;
            if (land.yes && on(*o)) broken += e.etaS < o->clearS;
            if (off.yes) {
                broken += o->role == R::Final && (o->distNm < 2.5 || o->etaS < nowS + rollS);
                broken += on(*o);
                broken += o->role == R::Departing && nowS < o->sinceS + (o->heavy ? 120 : 60);
            }
        }
    }
    CHECK(broken == 0);
    CHECK(taken > 500);
    CHECK(refused > 500);
    CHECK(lands > 100);
    CHECK(takeoffs > 100);
}

// A9: what Radio's tower tells the book and asks it about the player.

TEST_CASE("runway book: nobody starts or lands in front of a player cleared for takeoff") {
    Field f;  // 0 and 2 are 3,000 ft apart, 4 crosses them
    const BookAnswer before = f.book.slotFree(arrival(2, 0, kNowS + 60, 1.5), kNowS);
    expect(before, W::None);
    f.book.setPromise(0);
    // Also the one on short final, which the slots kept for a player who holds leave alone.
    expect(f.book.slotFree(arrival(2, 0, kNowS + 60, 1.5), kNowS), W::PlayerWaiting, kNowS + 75);
    expect(f.book.slotFree(arrival(2, 1, kNowS + 74), kNowS), W::PlayerWaiting, kNowS + 75);
    expect(f.book.slotFree(arrival(2, 0, kNowS + 75), kNowS), W::None);
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 40), W::PlayerWaiting);
    expect(f.book.mayTakeOff(departure(3, 4, 0), kNowS, 40), W::PlayerWaiting);
    expect(f.book.slotFree(arrival(2, 2, kNowS + 30), kNowS), W::None);  // the parallel
    expect(f.book.mayTakeOff(departure(3, 2, 0), kNowS, 40), W::None);
    // It has no end of its own.
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS + 3600, 40), W::PlayerWaiting);
    f.book.setPromise(-1);
    expect(f.book.slotFree(arrival(2, 0, kNowS + 60, 1.5), kNowS), W::None);
}

TEST_CASE("runway book: why a cleared player's runway is kept, as it stands") {
    Field f;
    f.book.setPromise(0);
    // 70 s: past what a player on the runway holds off by itself, within the clearance's 75.
    const BookEntry late = arrival(2, 0, kNowS + 70, 2.5);
    f.player(D::Holding, 0, f.at(0, 40, 90));
    expect(f.book.slotFree(late, kNowS), W::PlayerWaiting);
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 40), W::PlayerWaiting);
    f.player(D::OnRunway, 0, f.at(0, 100, 0));
    expect(f.book.slotFree(late, kNowS), W::PlayerOnRunway, kNowS + 75);
    expect(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 40), W::PlayerOnRunway);
    expect(f.book.slotFree(arrival(2, 4, kNowS + 70), kNowS), W::PlayerOnRunway);  // it crosses
    f.player(D::Departing, 0, f.at(0, 600, 0, 60));
    expect(f.book.slotFree(late, kNowS), W::PlayerDeparting, kNowS + 75);
    CHECK(f.book.mayTakeOff(departure(3, 0, 0), kNowS, 40).why == W::PlayerDeparting);
}

TEST_CASE("runway book: whether the player may land, and who is ahead of it") {
    Field f;
    const double etaS = kNowS + 120;
    f.player(D::Arriving, 0, f.at(0, -5000, 0, 90, false), etaS);
    CHECK(f.book.landBlocker(0, etaS) == nullptr);
    CHECK(f.book.aheadOfPlayer(0, etaS) == nullptr);
    CHECK(f.book.stillOn(0, etaS) == nullptr);

    // Two ahead on final that are off in time, one behind, one on the parallel.
    CHECK(f.book.add(arrival(1, 0, kNowS + 20, 0.5)));
    CHECK(f.book.add(arrival(2, 1, kNowS + 200, 6)));
    CHECK(f.book.add(arrival(3, 2, kNowS + 40, 1)));
    CHECK(f.book.observe(arrival(4, 0, kNowS + 60, 1.6)));
    CHECK(f.book.landBlocker(0, etaS) == nullptr);
    REQUIRE(f.book.aheadOfPlayer(0, etaS) != nullptr);
    CHECK(f.book.aheadOfPlayer(0, etaS)->id == 4);  // the one directly ahead
    CHECK(f.book.number(kPlayerId) == 3);
    CHECK(f.book.numberFor(0, etaS) == 3);
    CHECK(f.book.numberFor(0, etaS, [](const BookEntry& e) { return e.id == 4; }) == 2);
    CHECK(f.book.numberFor(0, kNowS + 10) == 1);
    REQUIRE(f.book.aheadOfPlayer(0, etaS, [](const BookEntry& e) { return e.id == 4; }) != nullptr);
    CHECK(f.book.aheadOfPlayer(0, etaS, [](const BookEntry& e) { return e.id == 4; })->id == 1);

    // Off the runway 10 s before the player is there, or not.
    BookEntry late = arrival(4, 0, etaS - 45, 2);
    late.clearS = etaS - 10;
    CHECK(f.book.observe(late));
    CHECK(f.book.landBlocker(0, etaS) == nullptr);
    late.clearS = etaS - 9;
    CHECK(f.book.observe(late));
    REQUIRE(f.book.landBlocker(0, etaS) != nullptr);
    CHECK(f.book.landBlocker(0, etaS)->id == 4);
    CHECK(f.book.landBlocker(2, etaS) == nullptr);

    // Of several the one that clears last.
    BookEntry on = arrival(5, 4, kNowS, 0);
    on.role = R::OnRunway;
    on.clearS = etaS + 30;
    CHECK(f.book.observe(on));
    CHECK(f.book.landBlocker(0, etaS)->id == 5);
    REQUIRE(f.book.stillOn(0, etaS) != nullptr);
    CHECK(f.book.stillOn(0, etaS)->id == 5);
    CHECK(f.book.stillOn(0, etaS, [](const BookEntry&) { return false; }) == nullptr);
    on.clearS = etaS;  // off by then, if only just
    CHECK(f.book.observe(on));
    CHECK(f.book.stillOn(0, etaS) == nullptr);

    // One rolling is in the way until it has gone, and on the runway only while on the ground.
    f.book.remove(5);
    f.book.remove(4);
    BookEntry off = departure(6, 0, kNowS, 1000);
    off.clearS = etaS + 20;
    CHECK(f.book.observe(off));
    CHECK(f.book.landBlocker(0, etaS)->id == 6);
    CHECK(f.book.stillOn(0, etaS)->id == 6);
    off.airborne = true;
    CHECK(f.book.observe(off));
    CHECK(f.book.stillOn(0, etaS) == nullptr);

    // A circuit that is only booked is not one more aircraft ahead.
    f.book.remove(6);
    CHECK(f.book.observe(arrival(0x80000007u, 0, kNowS + 90, kPlannedNm)));
    CHECK(f.book.numberFor(0, etaS) == 2);
    CHECK(f.book.aheadOfPlayer(0, etaS)->id == 1);
}

TEST_CASE("runway book: whether the player may take off") {
    Field f;
    f.player(D::Holding, 0, f.at(0, 40, 90));
    CHECK(f.book.takeoffBlocker(0, kNowS) == nullptr);

    // Final: 2.5 NM and 90 s.
    CHECK(f.book.add(arrival(1, 1, kNowS + 90, 2.5)));
    CHECK(f.book.takeoffBlocker(0, kNowS) == nullptr);
    CHECK(f.book.observe(arrival(1, 1, kNowS + 89, 2.5)));
    CHECK(f.book.takeoffBlocker(0, kNowS)->id == 1);
    CHECK(f.book.observe(arrival(1, 1, kNowS + 100, 2.4)));
    CHECK(f.book.takeoffBlocker(0, kNowS)->id == 1);
    CHECK(f.book.observe(arrival(2, 0, kNowS + 40, 1)));
    CHECK(f.book.takeoffBlocker(0, kNowS)->id == 2);  // the nearest
    CHECK(f.book.takeoffBlocker(2, kNowS) == nullptr);

    // What is on the pavement, or leaving it, is named first.
    BookEntry on = arrival(3, 4, kNowS, 0);
    on.role = R::OnRunway;
    CHECK(f.book.observe(on));
    CHECK(f.book.takeoffBlocker(0, kNowS)->id == 3);
    f.book.remove(3);
    f.book.remove(2);
    f.book.remove(1);
    BookEntry off = departure(4, 0, kNowS, 5000);
    CHECK(f.book.observe(off));
    CHECK(f.book.takeoffBlocker(0, kNowS)->id == 4);
    off.aheadFt = 6500, off.airborne = true;  // gone
    CHECK(f.book.observe(off));
    CHECK(f.book.takeoffBlocker(0, kNowS) == nullptr);
}
