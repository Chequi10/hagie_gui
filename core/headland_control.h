#pragma once

#include <cstdint>

namespace HeadlandControl
{
    enum class Action
    {
        Hold,
        Raise,
        Stop,
        Abort
    };

    struct Decision
    {
        Action action;
        uint16_t targetMm;
    };

    inline Decision evaluate(
        bool ready,
        bool reached,
        bool upperLimit,
        int heightMm,
        int maximumMm,
        uint64_t elapsedMs)
    {
        if (!ready || maximumMm <= 0 || maximumMm > 32767)
            return {Action::Abort, 0};

        if (reached)
            return {Action::Hold, 0};

        if (upperLimit || heightMm >= maximumMm)
            return {Action::Stop, 0};

        if (elapsedMs > 20000)
            return {Action::Abort, 0};

        return {
            Action::Raise,
            static_cast<uint16_t>(maximumMm)
        };
    }
}
