#pragma once
// A repeatable random sequence from a place (W9b, W9c): the same two keys and salt give the same
// values every time. Integers only, so every platform agrees.

#include <cstdint>

namespace fsim::world {

inline std::uint64_t mix64(std::uint64_t z) {  // splitmix64's finalizer
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

class PositionHash {
public:
    // The keys are integers that name the place; the salt tells its users apart.
    PositionHash(std::uint64_t keyA, std::uint64_t keyB, std::uint64_t salt)
        : state_(mix64(mix64(keyA + salt) + keyB)) {}
    // 0 <= value < 1
    double next() {
        state_ += 0x9E3779B97F4A7C15ULL;
        return static_cast<double>(mix64(state_) >> 11) * 0x1p-53;
    }

private:
    std::uint64_t state_ = 0;
};

}  // namespace fsim::world
