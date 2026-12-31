#pragma once
#include <LovyanGFX.hpp>

namespace aircraft_photo {
struct Info {
  bool pending = false;
  uint32_t pageId = 0;
  char artist[32]{};
  char license[16]{};
};
void noteTime(uint64_t ms);
void begin();
void request(const char* registration);
void cancel();
Info status(const char* registration);
bool paint(LovyanGFX& dst, const char* registration, uint32_t pageId, int x, int y);
}
