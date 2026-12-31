#pragma once

#include "core/height_reference_mode.h"
#include "vision/vision_height_source.h"

#include <cmath>
#include <limits>

namespace height_reference
{

using BodyResult = VisionHeightSource::BodyVisionResult;

struct TasselFrameInput
{
    int camera_index = -1;

    std::uint64_t capture_timestamp_ms = 0;
    std::uint64_t received_timestamp_ms = 0;

    float height_mm = 0.0f;
    bool height_valid = false;
};

// Convertir una medicion de panojas al formato existente.
// No modifica VisionHeightSource ni la anticipacion.

inline BodyResult fromTassels(
    const TasselFrameInput& input,
    std::uint64_t now_ms)
{
    BodyResult result {};

    constexpr std::uint64_t TIMEOUT_MS = 500;

    if (input.camera_index < 0 ||
        input.camera_index >= 5 ||
        input.capture_timestamp_ms == 0 ||
        input.received_timestamp_ms <
            input.capture_timestamp_ms ||
        now_ms < input.received_timestamp_ms ||
        now_ms - input.capture_timestamp_ms > TIMEOUT_MS)
    {
        return result;
    }

    // Incluso sin panojas, una captura reciente
    // sigue siendo una captura valida de la camara.
    result.camera_index = input.camera_index;

    result.capture_timestamp_ms =
        input.capture_timestamp_ms;

    result.timestamp_ms =
        input.received_timestamp_ms;

    if (!input.height_valid ||
        !std::isfinite(input.height_mm) ||
        input.height_mm < 0.5f ||
        input.height_mm >
            std::numeric_limits<std::uint16_t>::max())
    {
        return result;
    }

    result.height_mm =
        static_cast<std::uint16_t>(
            std::lround(input.height_mm));

    result.valid = true;

    return result;
}

// Selector independiente de referencia.

inline BodyResult select(
    Mode mode,
    const BodyResult& foliage,
    const BodyResult& tassels)
{
    switch (mode)
    {
        case Mode::Foliage:
            return foliage;

        case Mode::Tassels:
            return tassels;

        case Mode::Mixed:
            return {};
    }

    return {};
}

}
