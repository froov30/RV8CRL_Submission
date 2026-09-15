// Makes MoveIt's own randomness reproducible inside the benchmark executable.
//
// ompl::RNG::setSeed() only seeds OMPL. MoveIt's constraint samplers (goal-region sampling) and the KDL
// plugin's random restarts draw from random_numbers::RandomNumberGenerator, whose default constructor seeds
// itself from the OS. This file defines that constructor in the executable (exported, so the dynamic linker
// binds MoveIt's calls to it instead of librandom_numbers.so) and derives each instance's seed from the
// benchmark seed and a construction counter. Same seed + same sequence of calls => same random streams.
#include "deterministic_rng.hpp"

#include <random_numbers/random_numbers.h>

#include <atomic>

namespace rv8crl_bench
{
namespace
{
std::atomic<std::uint64_t> base_seed{ 0 };
std::atomic<std::uint64_t> instances{ 0 };

std::uint32_t splitmix(std::uint64_t x)
{
  x += 0x9E3779B97F4A7C15ull;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
  return static_cast<std::uint32_t>((x ^ (x >> 31)) & 0xFFFFFFFFull);
}
}  // namespace

void seedMoveItRandomNumbers(std::uint64_t seed)
{
  base_seed = seed;
  instances = 0;
}

std::uint64_t moveItRandomNumberGenerators()
{
  return instances;
}

std::uint32_t nextMoveItSeed()
{
  return splitmix(base_seed * 0x100000001B3ull + instances++);
}
}  // namespace rv8crl_bench

namespace random_numbers
{
RandomNumberGenerator::RandomNumberGenerator() : RandomNumberGenerator(rv8crl_bench::nextMoveItSeed())
{
}
}  // namespace random_numbers
