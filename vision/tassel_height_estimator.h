#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace tassel_height
{
constexpr std::size_t BODY_COUNT = 6;

struct Observation
{
    std::size_t body_index = 0;
    float height_mm = 0.0f;
    bool valid = false;
};

struct BodyEstimate
{
    bool valid = false;
    float height_mm = 0.0f;
    std::size_t sample_count = 0;
};

using FrameEstimate = std::array<BodyEstimate, BODY_COUNT>;

// Observaciones de un mismo frame de una camara frontal.
// No conserva consignas ni modifica controladores.
inline FrameEstimate estimate(
    const std::vector<Observation>& observations)
{
    FrameEstimate result{};

    std::array<
        std::vector<float>,
        BODY_COUNT
    > samples;

    for (const auto& observation : observations)
    {
        if (!observation.valid ||
            observation.body_index >= BODY_COUNT ||
            !std::isfinite(observation.height_mm) ||
            observation.height_mm <= 0.0f)
        {
            continue;
        }

        samples[observation.body_index].push_back(
            observation.height_mm);
    }

    for (std::size_t body = 0; body < BODY_COUNT; ++body)
    {
        auto& heights = samples[body];

        if (heights.empty())
            continue;

        std::sort(heights.begin(), heights.end());

        const std::size_t middle = heights.size() / 2;

        const float median =
            heights.size() % 2 != 0
                ? heights[middle]
                : 0.5f * heights[middle - 1] +
                  0.5f * heights[middle];

        result[body] = {
            true,
            median,
            heights.size()
        };
    }

    return result;
}
}
