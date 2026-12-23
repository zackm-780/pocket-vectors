#include <doctest/doctest.h>

#include <string>

#include "traffic/AirportOps.h"

using namespace fsim;
using namespace fsim::traffic;

namespace {

constexpr double kKothLonDeg = -124.246;  // UTC-8, UTC-7 in summer

Airport towered(const std::string& hours, double lonDeg = kKothLonDeg) {
    Airport a;
    a.ident = "KOTH";
    a.lonDeg = lonDeg;
    a.ops.towerCall = "NORTH BEND";
    a.ops.towerHours = hours;
    return a;
}

bool openAt(const Airport& a, int year, int month, int day, int hour, int minute) {
    world::UtcTime t;
    t.year = year;
    t.month = month;
    t.day = day;
    t.hour = hour;
    t.minute = minute;
    return towerOpen(a, t);
}

// Closed the minute before, open from this UTC minute.
void checkOpens(const Airport& a, int year, int month, int day, int hour) {
    CAPTURE(year);
    CAPTURE(month);
    CAPTURE(day);
    CAPTURE(hour);
    CHECK_FALSE(openAt(a, year, month, day, hour - 1, 59));
    CHECK(openAt(a, year, month, day, hour, 0));
}
void checkCloses(const Airport& a, int year, int month, int day, int hour) {
    CAPTURE(year);
    CAPTURE(month);
    CAPTURE(day);
    CAPTURE(hour);
    CHECK(openAt(a, year, month, day, hour - 1, 59));
    CHECK_FALSE(openAt(a, year, month, day, hour, 0));
}

}  // namespace

TEST_CASE("traffic: tower hours are local clock time, with daylight time") {
    const Airport a = towered("0700-2100");
    checkOpens(a, 2026, 6, 15, 14);
    checkCloses(a, 2026, 6, 16, 4);  // the evening of the 15th
    checkOpens(a, 2026, 1, 15, 15);
    checkCloses(a, 2026, 1, 16, 5);
    // The day before and the day after each change.
    checkOpens(a, 2026, 3, 7, 15);
    checkCloses(a, 2026, 3, 8, 5);
    checkOpens(a, 2026, 3, 9, 14);
    checkCloses(a, 2026, 3, 10, 4);
    checkOpens(a, 2026, 10, 31, 14);
    checkCloses(a, 2026, 11, 1, 4);
    checkOpens(a, 2026, 11, 2, 15);
    checkCloses(a, 2026, 11, 3, 5);
    // 2027: March 14 and November 7.
    CHECK_FALSE(openAt(a, 2027, 3, 7, 14, 0));
    CHECK_FALSE(openAt(a, 2027, 3, 13, 14, 0));
    CHECK(openAt(a, 2027, 3, 14, 14, 0));
    CHECK(openAt(a, 2027, 11, 6, 14, 0));
    checkOpens(a, 2027, 11, 7, 15);
    // New Year's Eve: the UTC date is a day ahead of the local one.
    CHECK(openAt(a, 2027, 1, 1, 0, 0));
    checkCloses(a, 2027, 1, 1, 5);
}

TEST_CASE("traffic: tower hours in the hour the clocks change") {
    const Airport a = towered("0100-0230");
    // March: 01:59 PST is followed by 03:00 PDT.
    checkOpens(a, 2026, 3, 8, 9);
    checkCloses(a, 2026, 3, 8, 10);
    // November: 01:59 PDT is followed by 01:00 PST.
    checkOpens(a, 2026, 11, 1, 8);
    CHECK(openAt(a, 2026, 11, 1, 8, 59));
    CHECK(openAt(a, 2026, 11, 1, 9, 0));
    CHECK(openAt(a, 2026, 11, 1, 10, 29));
    CHECK_FALSE(openAt(a, 2026, 11, 1, 10, 30));
}

TEST_CASE("traffic: tower hours to and across midnight") {
    for (const char* hours : {"0600-0000", "0600-2400"}) {
        const Airport a = towered(hours);
        CAPTURE(hours);
        checkOpens(a, 2026, 6, 15, 13);
        checkCloses(a, 2026, 6, 16, 7);
    }
    const Airport late = towered("0900-0100");
    checkOpens(late, 2026, 6, 15, 16);
    CHECK(openAt(late, 2026, 6, 16, 7, 0));  // local midnight
    checkCloses(late, 2026, 6, 16, 8);
}

TEST_CASE("traffic: unknown tower hours count as open, no tower as closed") {
    // 04:00 local, when a 0700-2100 tower is closed.
    for (const char* hours :
         {"24", "", "0700-2100 MON-FRI", "1500-0700Z++", "BY NOTAM", "0600-2200, SEASONAL",
          "700-2100", "0700-2460", "2400-0600", "0700/2100", "0800-0800", "0000-2400"}) {
        CAPTURE(hours);
        CHECK(openAt(towered(hours), 2026, 1, 15, 12, 0));
    }
    CHECK_FALSE(openAt(towered("  0700 - 2100 "), 2026, 1, 15, 12, 0));
    checkOpens(towered("  0700 - 2100 "), 2026, 1, 15, 15);

    Airport none = towered("24");
    none.ops.towerCall.clear();
    CHECK_FALSE(hasTower(none));
    CHECK(hasTower(towered("24")));
    CHECK_FALSE(openAt(none, 2026, 6, 15, 20, 0));
}

TEST_CASE("traffic: tower hours at an eastern longitude") {
    const Airport a = towered("0700-2100", -73.8);  // UTC-5
    checkOpens(a, 2026, 1, 15, 12);
    checkOpens(a, 2026, 6, 15, 11);
}

TEST_CASE("traffic: pattern altitude and right traffic") {
    Airport a;
    a.elevFt = 200;
    CHECK(patternAltMslFt(a, false) == doctest::Approx(1200));
    CHECK(patternAltMslFt(a, true) == doctest::Approx(1700));
    a.ops.patternAltMslFt = 1029;
    CHECK(patternAltMslFt(a, false) == doctest::Approx(1029));
    CHECK(patternAltMslFt(a, true) == doctest::Approx(1700));  // 1,500 ft above the field is higher
    a.ops.patternAltMslFt = 1600;
    CHECK(patternAltMslFt(a, true) == doctest::Approx(2100));  // 500 ft above the published one

    CHECK_FALSE(rightTraffic(a, "28R"));
    a.ops.rightTraffic = {"28R", "10R"};
    CHECK(rightTraffic(a, "28R"));
    CHECK(rightTraffic(a, "10R"));
    CHECK_FALSE(rightTraffic(a, "28L"));
    CHECK_FALSE(rightTraffic(a, "28"));
    CHECK_FALSE(rightTraffic(a, ""));
}

TEST_CASE("traffic: the name on the radio") {
    auto name = [](const char* airportName) {
        Airport a;
        a.ident = "KXYZ";
        a.name = airportName;
        return radioName(a);
    };
    CHECK(name("Corvallis Municipal Airport") == "CORVALLIS");
    CHECK(name("Cape Blanco State Airport") == "CAPE BLANCO");
    CHECK(name("Pearson Field") == "PEARSON");
    CHECK(name("Field of Dreams Airport") == "FIELD OF DREAMS");
    CHECK(name("Seattle\xE2\x80\x93Tacoma International Airport") == "SEATTLE TACOMA");
    CHECK(name("Arcata\xE2\x80\x94"
               "Eureka  Airport") == "ARCATA EUREKA");
    CHECK(name("Myrtle Creek - Tri-City Field") == "MYRTLE CREEK TRI CITY");
    CHECK(name("Sportsman Airpark/Newberg") == "SPORTSMAN");
    CHECK(name("Bandon (State) Airport") == "BANDON");
    CHECK(name("State Airport") == "STATE");
    CHECK(name("Airport") == "AIRPORT");
    CHECK(name("Municipal Airport") == "MUNICIPAL");
    CHECK(name("Pe\xC3\xB1"
               "a Executive Airport") == "PE\xC3\xB1"
                                         "A");
    CHECK(name("") == "KXYZ");
    CHECK(name("(Private)") == "KXYZ");
    CHECK(radioName(towered("24")) == "NORTH BEND");
}
