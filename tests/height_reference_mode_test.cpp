#include "core/height_reference_mode.h"

#include <cassert>
#include <iostream>

int main()
{
    using namespace height_reference;

    assert(fromConfigValue(0) == Mode::Foliage);
    assert(fromConfigValue(1) == Mode::Tassels);
    assert(fromConfigValue(2) == Mode::Mixed);

    assert(fromConfigValue(-1) == Mode::Foliage);
    assert(fromConfigValue(99) == Mode::Foliage);

    assert(isImplemented(Mode::Foliage));
    assert(isImplemented(Mode::Tassels));
    assert(!isImplemented(Mode::Mixed));

    assert(modeForCurrentBuild(Mode::Tassels)
           == Mode::Tassels);

    assert(modeForCurrentBuild(Mode::Mixed)
           == Mode::Foliage);

    assert(allowsAutomaticOutput(Mode::Foliage));
    assert(!allowsAutomaticOutput(Mode::Tassels));
    assert(!allowsAutomaticOutput(Mode::Mixed));

    std::cout << "[OK] 13 pruebas de referencia de altura\n";

    return 0;
}
