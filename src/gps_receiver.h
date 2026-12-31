#pragma once
#include <stdint.h>
#include "airport_db.h"

namespace gps {
enum class State { Unavailable, NoData, NoFix, Stale, Fixed };
struct Reading {
  State state = State::Unavailable;
  int satellites = -1;
  const airport_db::Airport* nearest = nullptr;
  float km = 0, lat = 0, lon = 0;
  uint32_t sampleMs = 0;
};
void begin();
Reading read();

// Held by the UI. Only distinct, fresh position samples count towards a change.
struct Follow {
  bool initial = true;
  const airport_db::Airport* pending = nullptr;
  uint32_t pendingMs = 0;
  bool ready(const Reading& reading, const airport_db::Airport* current);
};
}
