#ifndef FIELDFLEET_SCENARIOS_SURVEY_HPP
#define FIELDFLEET_SCENARIOS_SURVEY_HPP

#include <cstdint>
#include <filesystem>
#include <functional>

#include <nlohmann/json.hpp>

namespace fieldfleet::scenarios {

inline constexpr std::int64_t step_ns = 500'000'000;

// Invoke the observer once per tick, including the initial and terminal frames.
// Return true when the configured survey completes with all survivors landed.
bool run(const std::filesystem::path& yaml_path, std::int64_t seed,
         const std::function<void(const nlohmann::json&)>& observe);

}  // namespace fieldfleet::scenarios

#endif
