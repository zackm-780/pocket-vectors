#pragma once
// Counts heap allocations (operator new) of the calling thread, for the no-allocation checks. The
// replacement operators apply to the whole test program; only the count is extra.

#include <cstddef>

namespace fsim::test {

std::size_t allocationCount();

}  // namespace fsim::test
