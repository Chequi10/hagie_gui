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
    assert(!isImplemented(Mode::Tassels));
    assert(!isImplemented(Mode::Mixed));

    assert(modeForCurrentBuild(Mode::Tassels)
           == Mode::Foliage);

    assert(modeForCurrentBuild(Mode::Mixed)
           == Mode::Foliage);

    std::cout << "[OK] 10 pruebas de referencia de altura\n";

    return 0;
}
