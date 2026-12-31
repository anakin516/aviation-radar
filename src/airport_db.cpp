#include "airport_db.h"
#include <string.h>
#include <math.h>
namespace airport_db {
static constexpr Airport airports[] = {
#include "airports.inc"
};
const Airport* find(const char* code) {
  if (!code) return nullptr;
  const size_t n = strlen(code);
  if (n != 3 && n != 4) return nullptr;
  for (const auto& a : airports) {
    if (!strcmp(code, n == 3 ? a.iata : a.icao)) return &a;
  }
  return nullptr;
}

static constexpr float rad = 0.01745329252f, earthKm = 6371.0088f;
float distanceKm(float lat, float lon, const Airport& a) {
  const float x = sinf((a.lat-lat)*rad/2);
  const float y = sinf(remainderf(a.lon-lon,360.0f)*rad/2);
  const float h = x*x + cosf(lat*rad)*cosf(a.lat*rad)*y*y;
  return 2*earthKm*asinf(sqrtf(fminf(1, fmaxf(0,h))));
}

const Airport* nearest(float lat, float lon, float& km) {
  km = INFINITY;
  if (!isfinite(lat) || !isfinite(lon) || fabsf(lat)>90 || fabsf(lon)>180) return nullptr;
  const Airport* best = nullptr;
  for (const auto& a : airports) {
    // Latitude separation alone gives a lower bound on great-circle distance.
    if (fabsf(a.lat-lat)*(earthKm*rad) >= km) continue;
    const float distance = distanceKm(lat,lon,a);
    if (distance < km) { best = &a; km = distance; }
  }
  return best;
}
}
