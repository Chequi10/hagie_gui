#include "height_anticipation_controller.h"

#include <cmath>
#include <algorithm>

HeightAnticipationController::HeightAnticipationController()
{
    // Cuerpo fisico 6: valores estimados de las pruebas.
    configurations[5].up_speed_mm_s = 380.0;
    configurations[5].down_speed_mm_s = 340.0;
}

void HeightAnticipationController::reset()
{
    for (auto& history : histories)
        history.clear();

    activeTargets.fill(ActiveTarget{});
}

void HeightAnticipationController::resetBody(
    std::size_t body)
{
    if (body < BODY_COUNT)
    {
        histories[body].clear();
        activeTargets[body] = ActiveTarget{};
    }
}

void HeightAnticipationController::setBodyConfiguration(
    std::size_t body,
    const BodyConfiguration& config)
{
    if (body >= BODY_COUNT)
        return;

    if (!std::isfinite(config.detection_distance_mm) ||
        !std::isfinite(config.up_speed_mm_s) ||
        !std::isfinite(config.down_speed_mm_s) ||
        !std::isfinite(config.hydraulic_delay_ms) ||
        !std::isfinite(config.deadband_mm) ||
        !std::isfinite(config.down_anticipation_ms) ||
        config.down_anticipation_ms < 0.0 ||
        config.down_anticipation_ms >
            config.hydraulic_delay_ms ||
        config.detection_distance_mm <= 0.0 ||
        config.detection_distance_mm > HISTORY_DISTANCE_MM ||
        config.up_speed_mm_s <= 0.0 ||
        config.down_speed_mm_s <= 0.0 ||
        config.hydraulic_delay_ms < 0.0 ||
        config.deadband_mm < 0.0)
    {
        configurations[body].enabled = false;
        resetBody(body);
        return;
    }

    configurations[body] = config;

    resetBody(body);
}

HeightAnticipationController::BodyConfiguration
HeightAnticipationController::getBodyConfiguration(
    std::size_t body) const
{
    if (body >= BODY_COUNT)
        return {};

    return configurations[body];
}


// ============================================================
// HISTORIAL ESPACIAL
// ============================================================

void HeightAnticipationController::addSample(
    std::size_t body,
    double travelDistanceMm,
    uint16_t heightMm,
    bool valid)
{
    if (body >= BODY_COUNT)
        return;

    if (!std::isfinite(travelDistanceMm) ||
        travelDistanceMm < 0.0)
    {
        resetBody(body);
        return;
    }

    const auto& config = configurations[body];

    if (!config.enabled)
        return;

    auto& history = histories[body];

    const double positionMm =
        travelDistanceMm +
        config.detection_distance_mm;

    if (!history.empty() &&
        positionMm < history.back().position_mm)
    {
        resetBody(body);
    }

    HeightSample sample;

    sample.position_mm = positionMm;
    sample.height_mm = valid ? heightMm : 0;
    sample.valid = valid;

    // No conservar objetivos anticipados que atraviesen
    // una posicion sin informacion valida.
    if (!valid &&
        activeTargets[body].valid &&
        activeTargets[body].position_mm >= positionMm)
    {
        activeTargets[body] = ActiveTarget{};
    }

    if (!history.empty() &&
        positionMm == history.back().position_mm)
    {
        history.back() = sample;
    }
    else
    {
        history.push_back(sample);
    }

    while (!history.empty() &&
        history.front().position_mm <
        travelDistanceMm - HISTORY_DISTANCE_MM)
    {
        history.pop_front();
    }

    while (history.size() > MAX_SAMPLES)
    {
        history.pop_front();
    }
}


// ============================================================
// CALCULO DE ANTICIPACION
// ============================================================

HeightAnticipationController::Result
HeightAnticipationController::calculate(
    std::size_t body,
    double travelDistanceMm,
    double speedKmh,
    double encoderHeightMm,
    double encoderVelocityMmS)
{
    Result result;

    if (body >= BODY_COUNT)
        return result;

    if (!std::isfinite(travelDistanceMm) ||
        !std::isfinite(speedKmh) ||
        !std::isfinite(encoderHeightMm) ||
        !std::isfinite(encoderVelocityMmS) ||
        travelDistanceMm < 0.0 ||
        encoderHeightMm < 0.0 ||
        speedKmh < 0.0)
    {
        resetBody(body);
        return result;
    }

    const auto& config = configurations[body];
    const auto& history = histories[body];

    auto& active = activeTargets[body];

    if (!config.enabled || history.empty())
        return result;

    if (active.valid &&
        travelDistanceMm < active.last_travel_mm)
    {
        resetBody(body);
        return result;
    }

    if (speedKmh < 0.1)
        return result;

    if (travelDistanceMm > history.back().position_mm)
    {
        resetBody(body);
        return result;
    }

    const double speedMmPerMs = speedKmh / 3.6;

    // Prediccion conservadora durante el descenso.
    const double verticalVelocity =
        std::clamp(
            encoderVelocityMmS,
            -config.down_speed_mm_s,
            0.0);

    const double predictedEncoderMm =
        std::max(
            0.0,
            encoderHeightMm +
            verticalVelocity *
            config.hydraulic_delay_ms / 1000.0);

    // Altura correspondiente a la posicion actual.
    const HeightSample* current = nullptr;

    for (const auto& sample : history)
    {
        if (sample.position_mm > travelDistanceMm)
            break;

        current = &sample;
    }

    // No utilizar alturas anteriores dentro de un tramo
    // sin mediciones. Invalidar tambien el objetivo retenido.
    if (current && !current->valid)
    {
        active = ActiveTarget{};
        result.spatial_gap = true;
        return result;
    }

    // Referencia de corte para diagnostico.
    if (current)
    {
        result.crop_at_cut_mm = current->height_mm;
        result.crop_at_cut_valid = true;
    }

    const HeightSample* selected = current;

    // Compensacion del retardo de bajada.
    if (current &&
        config.down_anticipation_ms > 0.0)
    {
        const double futurePositionMm =
            travelDistanceMm +
            speedMmPerMs *
            config.down_anticipation_ms;

        const HeightSample* future = current;

        for (const auto& sample : history)
        {
            if (sample.position_mm >
                futurePositionMm)
            {
                break;
            }

            if (!sample.valid)
                break;

            future = &sample;
        }

        if (future->position_mm >
                travelDistanceMm &&
            future->height_mm <
                current->height_mm &&
            (!active.valid ||
             future->position_mm >=
                active.position_mm))
        {
            selected = future;
        }
    }

    // Buscar subidas futuras que requieren anticipacion.
    for (const auto& sample : history)
    {
        if (sample.position_mm <= travelDistanceMm)
            continue;

        // No anticipar movimientos a traves de
        // un tramo sin informacion valida.
        if (!sample.valid)
            break;

        if (active.valid &&
            sample.position_mm < active.position_mm)
        {
            continue;
        }

        const double errorMm =
            static_cast<double>(sample.height_mm) -
            predictedEncoderMm;

        if (errorMm <= config.deadband_mm)
            continue;

        const double movementTimeMs =
            config.hydraulic_delay_ms +
            errorMm * 1000.0 /
            config.up_speed_mm_s;

        const double anticipationMm =
            speedMmPerMs * movementTimeMs;

        const double remainingMm =
            sample.position_mm - travelDistanceMm;

        if (remainingMm <= anticipationMm)
        {
            if (!selected ||
                sample.height_mm > selected->height_mm)
            {
                selected = &sample;
            }
        }
    }

    // Mantener el objetivo anticipado hasta alcanzar
    // su posicion longitudinal.
    if (active.valid &&
        travelDistanceMm < active.position_mm)
    {
        if (!selected ||
            selected->height_mm <= active.height_mm)
        {
            result.target_mm = active.height_mm;
            result.remaining_distance_mm =
                active.position_mm - travelDistanceMm;

            result.valid = true;
        }
    }

    if (!result.valid && selected)
    {
        if (!active.valid ||
            selected->position_mm >= active.position_mm)
        {
            active.valid = true;
            active.position_mm = selected->position_mm;
            active.height_mm = selected->height_mm;
        }

        if (active.valid)
        {
            result.target_mm = active.height_mm;

            result.remaining_distance_mm =
                active.position_mm - travelDistanceMm;

            result.valid = true;
        }
    }

    if (!result.valid)
        return result;

    active.last_travel_mm = travelDistanceMm;

    const double errorMm =
        static_cast<double>(result.target_mm) -
        encoderHeightMm;

    const double hydraulicSpeed =
        errorMm >= 0.0
            ? config.up_speed_mm_s
            : config.down_speed_mm_s;

    if (std::abs(errorMm) > config.deadband_mm)
    {
        result.movement_time_ms =
            config.hydraulic_delay_ms +
            std::abs(errorMm) * 1000.0 /
            hydraulicSpeed;
    }

    result.anticipation_distance_mm =
        speedMmPerMs * result.movement_time_ms;

    result.insufficient_anticipation =
        result.anticipation_distance_mm >
        config.detection_distance_mm;

    return result;
}
