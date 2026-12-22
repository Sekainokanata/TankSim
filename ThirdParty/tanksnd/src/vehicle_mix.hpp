// Internal: the baked settings of the whole-vehicle mix, held by tanksnd_data (c_api.cpp).
#pragma once
#include "tanksnd/json.hpp"
#include "tanksnd/tanksnd_c.h"
namespace tanksnd {
const Json* dataVehicleMix(const tanksnd_data* d);   // NULL without data/vehicle_mix.json
}
