// The route: latitude, longitude in degrees, in driving order.
// Empty = the mode button starts the original obstacle-avoiding mode instead.
#pragma once
#include "geo.h"

constexpr rover::LatLon ROUTE[] = {
    // {56.000100, 10.000000},
    // {56.000100, 10.000200},
    {0, 0},   // end marker, keep this last
};
constexpr int ROUTE_LENGTH = sizeof(ROUTE) / sizeof(ROUTE[0]) - 1;
