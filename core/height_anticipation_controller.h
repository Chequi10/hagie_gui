#pragma once

#include <array>
#include <deque>
#include <cstddef>
#include <cstdint>

class HeightAnticipationController
{
public:

    static constexpr std::size_t BODY_COUNT = 6;

    struct BodyConfiguration
    {
        bool enabled = false;

        double detection_distance_mm = 1500.0;

        double up_speed_mm_s = 80.0;
        double down_speed_mm_s = 100.0;

        double hydraulic_delay_ms = 150.0;

        double down_anticipation_ms = 0.0;

        double deadband_mm = 10.0;
    };

    struct HeightSample
    {
        double position_mm = 0.0;

        uint16_t height_mm = 0;

        bool valid = false;
    };

    struct Result
    {
        uint16_t target_mm = 0;

        double movement_time_ms = 0.0;

        double remaining_distance_mm = 0.0;

        double anticipation_distance_mm = 0.0;

        uint16_t crop_at_cut_mm = 0;
        bool crop_at_cut_valid = false;

        bool insufficient_anticipation = false;

        // El cuerpo de corte atraviesa un tramo sin mediciones.
        bool spatial_gap = false;

        bool valid = false;
    };

    HeightAnticipationController();

    void reset();

    void resetBody(std::size_t body);

    void setBodyConfiguration(
        std::size_t body,
        const BodyConfiguration& config
    );

    BodyConfiguration getBodyConfiguration(
        std::size_t body
    ) const;

    void addSample(
        std::size_t body,
        double travelDistanceMm,
        uint16_t heightMm,
        bool valid
    );

    Result calculate(
        std::size_t body,
        double travelDistanceMm,
        double speedKmh,
        double encoderHeightMm,
        double encoderVelocityMmS = 0.0
    );

private:

    std::array<
        BodyConfiguration,
        BODY_COUNT
    > configurations {};

    std::array<
        std::deque<HeightSample>,
        BODY_COUNT
    > histories {};

    struct ActiveTarget
    {
        bool valid = false;

        double position_mm = 0.0;
        uint16_t height_mm = 0;

        double last_travel_mm = 0.0;
    };

    std::array<
        ActiveTarget,
        BODY_COUNT
    > activeTargets {};

    static constexpr double HISTORY_DISTANCE_MM =
        10000.0;

    static constexpr std::size_t MAX_SAMPLES =
        4096;
};
