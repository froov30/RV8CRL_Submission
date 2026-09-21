#pragma once

#include <cstdint>

namespace rv8crl_bench
{
/// Seed for every random_numbers::RandomNumberGenerator default-constructed after this call.
void seedMoveItRandomNumbers(std::uint64_t seed);
/// Number of generators constructed since seeding (used to verify the override is active).
std::uint64_t moveItRandomNumberGenerators();
std::uint32_t nextMoveItSeed();
}  // namespace rv8crl_bench
