#include "vision/height_reference_adapter.h"
#include <iostream>

int passed = 0;
int failed = 0;

void check(bool condition, const char* name)
{
    if (condition)
    {
        ++passed;
        std::cout << "[OK] " << name << '\n';
    }
    else
    {
        ++failed;
        std::cout << "[ERROR] " << name << '\n';
    }
}

int main()
{
    using namespace height_reference;

    BodyResult foliage {};

    foliage.height_mm = 1700;
    foliage.valid = true;
    foliage.timestamp_ms = 1100;
    foliage.capture_timestamp_ms = 1000;
    foliage.camera_index = 1;
    foliage.p95_valid = true;
    foliage.p95_mm = 1705.0f;

    TasselFrameInput input {
        1, 1000, 1150, 1950.0f, true
    };

    const auto tassels = fromTassels(input, 1200);

    const auto a =
        select(Mode::Foliage, foliage, tassels);

    check(a.valid && a.height_mm == 1700,
          "Follaje conserva altura original");

    check(a.capture_timestamp_ms == 1000 &&
          a.timestamp_ms == 1100 &&
          a.camera_index == 1 &&
          a.p95_valid && a.p95_mm == 1705.0f,
          "Follaje conserva metadatos originales");

    const auto b =
        select(Mode::Tassels, foliage, tassels);

    check(b.valid && b.height_mm == 1950,
          "Seleccion de altura por panojas");

    check(b.capture_timestamp_ms == 1000 &&
          b.timestamp_ms == 1150 &&
          b.camera_index == 1,
          "Panojas conserva captura y camara");

    input.height_valid = false;

    const auto missing = fromTassels(input, 1200);

    check(!missing.valid &&
          missing.capture_timestamp_ms == 1000,
          "Ausencia de panojas con camara activa");

    check(!select(Mode::Tassels, foliage, missing).valid,
          "No reemplazar panojas ausentes con follaje");

    input.height_valid = true;

    check(!fromTassels(input, 1600).valid,
          "Rechazo de captura antigua");

    check(!fromTassels(input, 900).valid,
          "Rechazo de timestamp futuro");

    input.height_mm = -100.0f;

    check(!fromTassels(input, 1200).valid,
          "Rechazo de altura invalida");

    check(!select(Mode::Mixed, foliage, tassels).valid,
          "Modo mixto todavia no implementado");

    std::cout << "\nCorrectos: " << passed
              << " | Fallidos: " << failed << '\n';

    return failed == 0 ? 0 : 1;
}
