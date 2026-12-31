#include "vision/tassel_height_estimator.h"
#include <iostream>
#include <limits>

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
    using namespace tassel_height;

    const auto r = estimate({
        {3, 1800.0f, true},
        {3, 1820.0f, true},
        {3, 2800.0f, true},
        {4, 1900.0f, true},
        {4, 1940.0f, true},
        {5, 2050.0f, true},
        {3, 999.0f, false},
        {3, 0.0f, true},
        {3, -100.0f, true},
        {3, std::numeric_limits<float>::quiet_NaN(), true},
        {3, std::numeric_limits<float>::infinity(), true},
        {6, 2000.0f, true}
    });

    check(r[3].valid,
          "Cuerpo 4 valido");

    check(r[3].height_mm == 1820.0f,
          "Mediana robusta cuerpo 4");

    check(r[3].sample_count == 3,
          "Rechazo de muestras invalidas");

    check(r[4].valid && r[4].height_mm == 1920.0f,
          "Mediana de dos panojas cuerpo 5");

    check(r[5].valid && r[5].height_mm == 2050.0f,
          "Una sola panoja cuerpo 6");

    check(r[5].sample_count == 1,
          "Cantidad cuerpo 6");

    check(!r[0].valid && !r[1].valid && !r[2].valid,
          "Cuerpos sin panojas no tienen altura valida");

    const auto empty = estimate({});

    bool allInvalid = true;

    for (const auto& body : empty)
        allInvalid &= !body.valid &&
                      body.sample_count == 0;

    check(allInvalid,
          "Nuevo frame vacio no conserva alturas");

    const auto onlyInvalid = estimate({
        {6, 1800.0f, true},
        {0, 1800.0f, false}
    });

    check(!onlyInvalid[0].valid && !onlyInvalid[5].valid,
          "Rechazo de cuerpo fuera de rango y deteccion invalida");

    const auto fresh = estimate({
        {3, 2100.0f, true}
    });

    check(fresh[3].valid &&
          fresh[3].height_mm == 2100.0f &&
          fresh[3].sample_count == 1,
          "Nueva medicion independiente");

    std::cout << "\nCorrectos: " << passed
              << " | Fallidos: " << failed << '\n';

    return failed == 0 ? 0 : 1;
}
