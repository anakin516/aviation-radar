#pragma once
#include <stdint.h>
namespace radar {
struct MapPoint { int16_t x; int16_t y; };
void begin();
void loop();
MapPoint projectTarget(float lat, float lon, float centerLat, float centerLon, float rangeNm);
}
