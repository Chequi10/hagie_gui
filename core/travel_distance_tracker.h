#pragma once

#include <cstdint>

class TravelDistanceTracker
{
public:

    enum class Source
    {
        MANUAL,
        SENSOR,
        PLAYBACK
    };

    struct Result
    {
        double distance_mm = 0.0;
        double speed_kmh = 0.0;
        bool valid = false;
    };

    void reset();

    Result updateManual(
        double speedKmh,
        uint64_t timestampMs
    );

    Result updateSensor(
        uint64_t totalPulses,
        double pulsesPerMeter,
        double speedKmh,
        uint32_t uptimeMs,
        bool valid
    );

    Result updatePlayback(
        double speedKmh,
        uint64_t frameIndex,
        double fps
    );

    Result getResult() const;

private:

    Source source = Source::MANUAL;

    bool initialized = false;

    double distanceMm = 0.0;
    double speedKmh = 0.0;
    bool valid = false;

    uint64_t lastTimestampMs = 0;
    uint64_t lastTotalPulses = 0;
    uint32_t lastUptimeMs = 0;
    uint64_t lastFrameIndex = 0;

    double lastPulsesPerMeter = 0.0;
    double lastFps = 0.0;
};
