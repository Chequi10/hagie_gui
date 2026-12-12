#include "travel_distance_tracker.h"

#include <cmath>

void TravelDistanceTracker::reset()
{
    *this = TravelDistanceTracker{};
}

TravelDistanceTracker::Result
TravelDistanceTracker::getResult() const
{
    return {distanceMm, speedKmh, valid};
}


// ============================================================
// VELOCIDAD MANUAL
// ============================================================

TravelDistanceTracker::Result
TravelDistanceTracker::updateManual(
    double newSpeedKmh,
    uint64_t timestampMs)
{
    if (!std::isfinite(newSpeedKmh) ||
        newSpeedKmh < 0.0)
    {
        reset();
        return getResult();
    }

    if (!initialized ||
        source != Source::MANUAL ||
        timestampMs < lastTimestampMs ||
        timestampMs - lastTimestampMs > 1000)
    {
        reset();

        source = Source::MANUAL;
        initialized = true;
        lastTimestampMs = timestampMs;
        speedKmh = newSpeedKmh;
        valid = true;

        return getResult();
    }

    const uint64_t elapsedMs =
        timestampMs - lastTimestampMs;

    distanceMm +=
        (speedKmh / 3.6) *
        static_cast<double>(elapsedMs);

    lastTimestampMs = timestampMs;
    speedKmh = newSpeedKmh;
    valid = true;

    return getResult();
}


// ============================================================
// SENSOR DE VELOCIDAD STM32
// ============================================================

TravelDistanceTracker::Result
TravelDistanceTracker::updateSensor(
    uint64_t totalPulses,
    double pulsesPerMeter,
    double newSpeedKmh,
    uint32_t uptimeMs,
    bool sensorValid)
{
    if (!sensorValid ||
        !std::isfinite(pulsesPerMeter) ||
        pulsesPerMeter <= 0.0 ||
        !std::isfinite(newSpeedKmh) ||
        newSpeedKmh < 0.0)
    {
        reset();
        return getResult();
    }

    if (!initialized ||
        source != Source::SENSOR ||
        totalPulses < lastTotalPulses ||
        pulsesPerMeter != lastPulsesPerMeter ||
        (uptimeMs - lastUptimeMs) > 0x80000000U)
    {
        reset();

        source = Source::SENSOR;
        initialized = true;

        lastTotalPulses = totalPulses;
        lastUptimeMs = uptimeMs;
        lastPulsesPerMeter = pulsesPerMeter;

        speedKmh = newSpeedKmh;
        valid = true;

        return getResult();
    }

    const uint64_t deltaPulses =
        totalPulses - lastTotalPulses;

    distanceMm +=
        static_cast<double>(deltaPulses) *
        1000.0 / pulsesPerMeter;

    lastTotalPulses = totalPulses;
    lastUptimeMs = uptimeMs;

    speedKmh = newSpeedKmh;
    valid = true;

    return getResult();
}


// ============================================================
// REPRODUCCION SVO2
// ============================================================

TravelDistanceTracker::Result
TravelDistanceTracker::updatePlayback(
    double newSpeedKmh,
    uint64_t frameIndex,
    double fps)
{
    if (!std::isfinite(newSpeedKmh) ||
        newSpeedKmh < 0.0 ||
        !std::isfinite(fps) ||
        fps <= 0.0)
    {
        reset();
        return getResult();
    }

    if (!initialized ||
        source != Source::PLAYBACK ||
        frameIndex < lastFrameIndex ||
        fps != lastFps)
    {
        reset();

        source = Source::PLAYBACK;
        initialized = true;

        lastFrameIndex = frameIndex;
        lastFps = fps;

        speedKmh = newSpeedKmh;
        valid = true;

        return getResult();
    }

    const uint64_t deltaFrames =
        frameIndex - lastFrameIndex;

    const double elapsedSeconds =
        static_cast<double>(deltaFrames) / fps;

    distanceMm +=
        (speedKmh / 3.6) *
        elapsedSeconds * 1000.0;

    lastFrameIndex = frameIndex;
    speedKmh = newSpeedKmh;
    valid = true;

    return getResult();
}
