#include "core/headland_control.h"
#include <iostream>

using namespace HeadlandControl;

int passed = 0;
int failed = 0;

void check(bool condition, const char *name)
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
    auto r = evaluate(true, false, false, 1200, 2200, 0);

    check(r.action == Action::Raise &&
          r.targetMm == 2200,
          "Subida a altura maxima calibrada");

    std::cout << "Consigna simulada D: "
              << r.targetMm << " mm\n";

    r = evaluate(true, false, false, 2200, 2200, 3000);

    check(r.action == Action::Stop,
          "Detencion por encoder");

    r = evaluate(true, false, true, 2100, 2200, 2000);

    check(r.action == Action::Stop,
          "Detencion anticipada por sensor superior");

    r = evaluate(true, true, false, 2195, 2200, 4000);

    check(r.action == Action::Hold,
          "No reactivar valvula al liberar sensor");

    r = evaluate(false, false, false, 1200, 2200, 0);

    check(r.action == Action::Abort,
          "Bloqueo por condiciones invalidas");

    r = evaluate(true, false, false, 1800, 2200, 20001);

    check(r.action == Action::Abort,
          "Detencion por tiempo maximo");

    r = evaluate(true, false, false, 1200, 40000, 0);

    check(r.action == Action::Abort,
          "Rechazo de consigna fuera de rango");

    r = evaluate(true, false, true, 2200, 2200, 3000);

    check(r.action == Action::Stop,
          "Ambos limites activos");

    r = evaluate(true, false, false, 2300, 2200, 0);

    check(r.action == Action::Stop,
          "Altura superior al maximo no genera movimiento");

    std::cout << "\nCorrectos: " << passed
              << " | Fallidos: " << failed << '\n';

    return failed == 0 ? 0 : 1;
}
