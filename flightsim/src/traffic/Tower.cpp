#include "traffic/Tower.h"

namespace fsim::traffic {

const char* playerCallName(PlayerCall call) {
    static constexpr const char* kNames[] = {
        "",          "INBOUND",        "READY FOR DEPARTURE", "GOING AROUND",
        "SAY AGAIN", "FOR THE OPTION", "LEAVING THE AREA",    "INBOUND"};
    return kNames[static_cast<int>(call)];
}

const char* radioNoText(RadioNo no) {
    static constexpr const char* kTexts[] = {
        "",
        "TRAFFIC IS OFF",
        "RADIO CHATTER IS OFF",
        "NO TOWER HERE",
        "TOWER CLOSED",
        "TOWER TOO FAR",
        "CALL AT THE RUNWAY",
    };
    return kTexts[static_cast<int>(no)];
}

void Tower::configure(const RadioConditions&) {
    forget();
}

void Tower::forget() {
    calls_ = {};
    asked_ = PlayerCall::None;
}

void Tower::setPlayerCallSign(std::string_view) {}

}  // namespace fsim::traffic
