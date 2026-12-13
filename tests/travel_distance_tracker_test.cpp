#include "core/travel_distance_tracker.h"

#include <iostream>
#include <cmath>
#include <cstdlib>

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

bool near(double a, double b)
{
    return std::abs(a - b) < 0.001;
}

int main()
{
    TravelDistanceTracker tracker;

    auto r = tracker.updateSensor(
        10000, 1000, 6.0, 1000, true);

    check(r.valid, "Sensor valido");
    check(near(r.distance_mm, 0),
          "Referencia inicial de distancia");

    r = tracker.updateSensor(
        10500, 1000, 6.0, 1300, true);

    check(near(r.distance_mm, 500),
          "Avance de 500 mm");

    r = tracker.updateSensor(
        11000, 1000, 6.0, 1600, true);

    check(near(r.distance_mm, 1000),
          "Avance acumulado de 1000 mm");

    r = tracker.updateSensor(
        11000, 1000, 6.0, 1600, true);

    check(near(r.distance_mm, 1000),
          "Telemetria repetida no suma distancia");

    r = tracker.updateSensor(
        12000, 1000, 3.0, 2800, true);

    check(near(r.distance_mm, 2000),
          "Distancia correcta al cambiar velocidad");

    check(near(r.speed_kmh, 3.0),
          "Actualizacion de velocidad");

    r = tracker.updateSensor(
        12000, 1000, 0.0, 3300, true);

    check(near(r.distance_mm, 2000),
          "Maquina detenida");

    r = tracker.updateSensor(
        12500, 1000, 6.0, 3600, true);

    check(near(r.distance_mm, 2500),
          "Reanudacion del avance");

    r = tracker.updateSensor(
        12500, 1000, 6.0, 3700, false);

    check(!r.valid,
          "Perdida de telemetria");

    r = tracker.updateSensor(
        13000, 1000, 6.0, 4000, true);

    check(r.valid && near(r.distance_mm, 0),
          "Recuperacion con nueva referencia");

    r = tracker.updateSensor(
        13500, 1000, 6.0, 4300, true);

    check(near(r.distance_mm, 500),
          "Avance despues de recuperacion");

    r = tracker.updateSensor(
        10, 1000, 6.0, 100, true);

    check(near(r.distance_mm, 0),
          "Reinicio del STM32");

    r = tracker.updateSensor(
        1010, 1000, 6.0, 700, true);

    check(near(r.distance_mm, 1000),
          "Avance despues del reinicio");

    r = tracker.updateSensor(
        1010, 2000, 6.0, 800, true);

    check(near(r.distance_mm, 0),
          "Cambio de calibracion");

    r = tracker.updateSensor(
        2010, 2000, 6.0, 1100, true);

    check(near(r.distance_mm, 500),
          "Nueva escala de pulsos");

    r = tracker.updateSensor(
        2010, 0, 6.0, 1200, true);

    check(!r.valid,
          "Sensor sin calibrar");

    r = tracker.updateManual(6.0, 1000);

    check(r.valid && near(r.distance_mm, 0),
          "Cambio a velocidad manual");

    r = tracker.updateManual(6.0, 2000);

    check(near(r.distance_mm, 1666.6666667),
          "Avance manual a 6 km/h");

    r = tracker.updateSensor(
        5000, 1000, 6.0, 2000, true);

    check(r.valid && near(r.distance_mm, 0),
          "Cambio de manual a sensor");

    std::cout << "\nPruebas correctas: "
              << passed << '\n';

    std::cout << "Pruebas fallidas: "
              << failed << '\n';

    return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
