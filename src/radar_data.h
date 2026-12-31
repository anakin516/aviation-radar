#pragma once

#include <Arduino.h>
#include "airport_db.h"

namespace radar_data {
constexpr size_t MAX_AIRCRAFT = 64;
constexpr size_t MAX_TRAIL_POINTS = 5;

/* 目标机型分类: 依据数据源返回的真实字段判断, 查不到就用通用符号, 不猜机型。 */
enum class AircraftClass : uint8_t { Generic, Wide, Narrow, Regional, Prop, Light, Helicopter, Glider, Uav, Count };

struct SymbolStyle { AircraftClass cls; uint8_t pixels; };
SymbolStyle symbolStyle(const char* type, const char* category);
AircraftClass classify(const char* type, const char* category);
const char* className(AircraftClass cls);

struct TrailPoint { float latitude; float longitude; };

struct Aircraft {
  char icao24[8];
  char callsign[12];
  char registration[16];
  char description[48];
  char type[8];        /* ICAO 机型代号, 例如 A320 / B738 / C172 */
  char category[4];    /* ADS-B 装备类别, 例如 A3 / B3 / C1 / O1 */
  float latitude;
  float longitude;
  float altitudeFt;
  float groundSpeedKt;
  float trackDeg;
  float positionAgeSec;
  TrailPoint trail[MAX_TRAIL_POINTS];
  uint8_t trailCount;
  bool hasAltitude;
  bool hasSpeed;
  bool hasTrack;
};

struct Snapshot {
  Aircraft aircraft[MAX_AIRCRAFT];
  size_t count;
  int httpStatus;
  uint32_t receivedAtMs;
  uint64_t serverNow;
  uint32_t successCount;
  uint32_t errorCount;
  uint32_t rateLimitedCount;
  uint32_t nextPollMs;
  char lastError[48];
};

void setAirport(const airport_db::Airport* airport);
void begin();
/* 取数任务正在使用 TLS/网络时为 true; 其他网络任务据此错开, 避免双 TLS 并发 */
bool fetching();
bool tryRouteWindow();
void finishRoute(int status);
void copySnapshot(Snapshot& out);
void setPollInterval(uint32_t intervalMs);   /* 设置页调整取数周期 */
} // namespace radar_data
