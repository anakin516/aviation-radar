#pragma once
namespace airport_db {
struct Airport {
  char iata[4], icao[5];
  float lat, lon;
  char name[39];
  const char* code() const { return iata[0] ? iata : icao; }
};
// Immutable pointers into flash, shared safely with the network task.
const Airport* find(const char* code);
float distanceKm(float lat, float lon, const Airport& airport);
const Airport* nearest(float lat, float lon, float& km);
}
