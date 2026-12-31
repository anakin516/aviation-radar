#include "radar_data.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include "radar_tls.h"
#include <esp_heap_caps.h>
#include <math.h>
#include <atomic>
#include <string.h>

#include "log.h"
#include "route_lookup.h"

namespace radar_data {
namespace {
const airport_db::Airport* center = nullptr;
// Only the worker mutates the current snapshot. The UI invalidates it immediately
// via generation, including A -> B -> A while A's request is still in flight.
uint32_t generation = 0, workerGeneration = 0;
uint32_t notBefore = 0;
constexpr uint32_t POLL_MS = 15000;
uint32_t g_pollIntervalMs = POLL_MS;
constexpr uint32_t ERROR_BACKOFF_MS = 30000;
constexpr uint32_t RATE_LIMIT_BACKOFF_MS = 90000;
constexpr float MAX_POSITION_AGE_SEC = 180.0f;
constexpr size_t MAX_RESPONSE_BYTES = 768 * 1024;
constexpr uint32_t FETCH_TASK_STACK_BYTES = 20480;

class PsramJsonAllocator : public ArduinoJson::Allocator {
 public:
  void* allocate(size_t size) override {
    size_t* header = (size_t*)heap_caps_malloc(size + sizeof(size_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!header) header = (size_t*)heap_caps_malloc(size + sizeof(size_t), MALLOC_CAP_8BIT);
    if (!header) return nullptr;
    *header = size;
    return header + 1;
  }
  void deallocate(void* ptr) override {
    if (ptr) heap_caps_free((size_t*)ptr - 1);
  }
  void* reallocate(void* ptr, size_t newSize) override {
    if (!ptr) return allocate(newSize);
    const size_t oldSize = *((size_t*)ptr - 1);
    void* next = allocate(newSize);
    if (!next) return nullptr;
    memcpy(next, ptr, oldSize < newSize ? oldSize : newSize);
    deallocate(ptr);
    return next;
  }
};
PsramJsonAllocator g_jsonAllocator;

// Exact ICAO designators. Pixel sizes are display tiers, not physical scale.
using Kind = AircraftClass;
struct TypeGroup { Kind cls; uint8_t pixels; const char* codes; };
constexpr TypeGroup groups[] = {
  {Kind::Wide, 22, "A388 B748 B744 B77W B779 A35K"},
  {Kind::Wide, 21, "A346 A345 A359 A343 B773 B772 B77L B78X B789 B742"},
  {Kind::Wide, 20, "A306 A310 A332 A333 A338 A339 A342 B762 B763 B764 B788 MD11 IL96"},
  {Kind::Narrow, 18, "A321 A21N B739 B39M B3XM B752 B753"},
  {Kind::Narrow, 17, "A320 A20N B738 B38M B737 B37M C919 MD82 MD83"},
  {Kind::Narrow, 16, "A318 A319 A19N B732 B733 B734 B735 B736 BCS1 BCS3"},
  {Kind::Regional, 15, "E190 E195 E290 E295 CRJX CRJ9 AJ27 SU95"},
  {Kind::Regional, 14, "E135 E145 E170 E75L E75S CRJ1 CRJ2 CRJ7"},
  {Kind::Prop, 15, "AT72 AT73 AT75 AT76 DH8D MA60"},
  {Kind::Prop, 13, "AT42 AT43 AT45 AT46 DH8A DH8B DH8C SF34 B350 PC12 C208"},
  {Kind::Light, 11, "C150 C152 C172 C182 C206 C210 SR20 SR22 DA40 DA42 PA28 PA32 BE36"},
  {Kind::Helicopter, 13, "R22 R44 R66 B06 B407 B429 EC35 EC45 H125 H135 H145 S76 A139 AS50"},
  {Kind::Glider, 13, "GLID DG10 DG80 G103 G109"},
  {Kind::Uav, 11, "UAV"},
};

Snapshot g_snapshot{};
/* Scratch buffer for the next fetch. It must not live on the task stack:
   one snapshot is several kilobytes and the TLS/JSON path already needs stack. */
Snapshot g_next{};
SemaphoreHandle_t g_mutex = nullptr;
TaskHandle_t g_task = nullptr;
std::atomic<bool> g_fetching{false};
SemaphoreHandle_t networkSlot = nullptr;
uint32_t lastRouteResponse = 0;
uint8_t failures = 0;
uint32_t lastReconnect = 0;


float numberOrNaN(JsonVariantConst v) {
  if (v.isNull() || (!v.is<float>() && !v.is<int>() && !v.is<unsigned>())) return NAN;
  return v.as<float>();
}

void copyText(char* dst, size_t capacity, const char* src) {
  if (!capacity) return;
  size_t n = src ? strnlen(src, capacity - 1) : 0;
  if (n) memcpy(dst, src, n);
  dst[n] = '\0';
}

void recordError(int status, const char* reason, uint32_t retryMs, bool rateLimited) {
  if (g_mutex) xSemaphoreTake(g_mutex, portMAX_DELAY);
  if (rateLimited) notBefore = millis() + retryMs;
  g_snapshot.httpStatus = status;
  g_snapshot.errorCount++;
  if (rateLimited) g_snapshot.rateLimitedCount++;
  g_snapshot.nextPollMs = millis() + retryMs;
  copyText(g_snapshot.lastError, sizeof(g_snapshot.lastError), reason);
  if (g_mutex) xSemaphoreGive(g_mutex);
  LOG_PRINTF("[ADSB] fetch status=%d error=%s backoff_ms=%lu\n", status, reason, (unsigned long)retryMs);
}

bool fetchOnce(const airport_db::Airport& airport) {
  const uint32_t fetchStart = millis();
  char url[112];
  snprintf(url,sizeof(url),"https://opendata.adsb.fi/api/v3/lat/%.6f/lon/%.6f/dist/80",airport.lat,airport.lon);
  LOG_PRINTF("[ADSB] fetch_start_ms=%lu center=%s lat=%.6f lon=%.6f\n",
             (unsigned long)fetchStart,airport.code(),airport.lat,airport.lon);
  if (WiFi.status() != WL_CONNECTED) {
    recordError(0, "wifi_offline", 5000, false);
    return false;
  }

  const uint32_t started = millis();
  static Endpoint endpoint;
  RadarTLS tls(endpoint);
  tls.setHandshakeTimeout(16);
  tls.useBuiltinCACertBundle();
  HTTPClient http;
  http.setTimeout(9000);
  http.setConnectTimeout(8000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  const char* headerKeys[] = {"Retry-After", "X-RateLimit-Remaining", "RateLimit-Remaining"};
  http.collectHeaders(headerKeys, sizeof(headerKeys) / sizeof(headerKeys[0]));
  if (!http.begin(tls, url)) {
    recordError(0, "http_begin", ERROR_BACKOFF_MS, false);
    return false;
  }
  http.addHeader("User-Agent", "AviationRadar/0.5.2");
  const int status = http.GET();
  if (status > 0) failures=0;
  if (status < 0) {
    http.end();
    if (failures < 255) ++failures;
    LOG_PRINTF("[NET] stage=%s status=%d failures=%u RSSI=%d heap=%u\n",tls.failure(),status,
               failures,WiFi.RSSI(),(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    // A failed DNS lookup can be local to the DHCP resolver. Restore the
    // project's existing fallback only after two successive transport errors.
    if (failures==2 && !strcmp(tls.failure(),"dns")) {
      WiFi.setDNS(IPAddress(223,5,5,5),IPAddress(119,29,29,29));
      LOG_PRINTLN("[NET] DNS fallback requested");
    }
    const uint32_t now=millis();
    if (failures>=3 && (!lastRouteResponse || now-lastRouteResponse>90000) &&
        (!lastReconnect || now-lastReconnect>=300000) && WiFi.status()==WL_CONNECTED &&
        (!strcmp(tls.failure(),"tcp") || !strcmp(tls.failure(),"dns"))) {
      lastReconnect=now;
      const bool startedReconnect=WiFi.reconnect();
      LOG_PRINTF("[NET] STA reconnect requested=%d cooldown=300s\n",startedReconnect);
    }
    recordError(status,tls.failure(),failures==1 ? 5000 : failures==2 ? 10000 : 30000,false);
    return false;
  }
  if (status != HTTP_CODE_OK) {
    const bool limited = status == 429;
    LOG_PRINTF("[ADSB] response status=%d retry_after=%s remaining=%s rate_remaining=%s\n",
               status, http.header("Retry-After").c_str(),
               http.header("X-RateLimit-Remaining").c_str(),
               http.header("RateLimit-Remaining").c_str());
    http.end();
    recordError(status, limited ? "rate_limited" : "http_status",
                limited ? RATE_LIMIT_BACKOFF_MS : ERROR_BACKOFF_MS, limited);
    return false;
  }

  const int contentLength = http.getSize();
  if (contentLength > (int)MAX_RESPONSE_BYTES) {
    http.end();
    recordError(status, "response_too_large", ERROR_BACKOFF_MS, false);
    return false;
  }

  String body = http.getString();
  if (body.length() == 0 || body.length() > MAX_RESPONSE_BYTES) {
    http.end();
    recordError(status, "response_body_size", ERROR_BACKOFF_MS, false);
    return false;
  }
  JsonDocument doc(&g_jsonAllocator);
  JsonDocument fields(&g_jsonAllocator);
  fields["now"] = true;
  for (auto key : {"hex","flight","r","desc","t","category","lat","lon","seen_pos","seen","alt_baro","gs","track"})
    fields["ac"][0][key] = true;
  DeserializationError jsonError = deserializeJson(doc, body, DeserializationOption::Filter(fields));
  if (jsonError || !doc["ac"].is<JsonArray>()) {
    http.end();
    LOG_PRINTF("[ADSB] JSON parse error=%s bytes=%u first=%02x\n",
               jsonError ? jsonError.c_str() : "none", (unsigned)body.length(),
               (unsigned)(uint8_t)body[0]);
    body = "";
    recordError(status, jsonError ? "json_parse" : "missing_ac", ERROR_BACKOFF_MS, false);
    return false;
  }

  Snapshot& next = g_next;
  memset(&next, 0, sizeof(next));
  next.httpStatus = status;
  next.serverNow = doc["now"].as<uint64_t>();
  JsonArrayConst rows = doc["ac"].as<JsonArrayConst>();
  for (JsonObjectConst row : rows) {
    if (next.count >= MAX_AIRCRAFT) break;
    const float lat = numberOrNaN(row["lat"]);
    const float lon = numberOrNaN(row["lon"]);
    if (!isfinite(lat) || !isfinite(lon) || fabsf(lat) > 90.0f || fabsf(lon) > 180.0f) continue;
    float age = numberOrNaN(row["seen_pos"]);
    if (!isfinite(age) || age < 0) age = numberOrNaN(row["seen"]);
    if (!isfinite(age) || age < 0 || age > MAX_POSITION_AGE_SEC) continue;

    Aircraft& a = next.aircraft[next.count++];
    copyText(a.icao24, sizeof(a.icao24), row["hex"] | "");
    copyText(a.callsign, sizeof(a.callsign), row["flight"] | "");
    copyText(a.registration, sizeof(a.registration), row["r"] | "");
    copyText(a.description, sizeof(a.description), row["desc"] | "");
    for (size_t j = strlen(a.callsign); j && a.callsign[j-1] == ' '; --j) a.callsign[j-1] = 0;
    copyText(a.type, sizeof(a.type), row["t"] | "");
    copyText(a.category, sizeof(a.category), row["category"] | "");
    a.latitude = lat;
    a.longitude = lon;
    a.positionAgeSec = age;
    a.altitudeFt = numberOrNaN(row["alt_baro"]);
    a.groundSpeedKt = numberOrNaN(row["gs"]);
    a.trackDeg = numberOrNaN(row["track"]);
    a.hasAltitude = isfinite(a.altitudeFt);
    a.hasSpeed = isfinite(a.groundSpeedKt);
    a.hasTrack = isfinite(a.trackDeg);

    for (size_t oldIndex = 0; oldIndex < g_snapshot.count; ++oldIndex) {
      const Aircraft& old = g_snapshot.aircraft[oldIndex];
      if (strcmp(old.icao24, a.icao24) != 0) continue;
      a.trailCount = old.trailCount;
      memcpy(a.trail, old.trail, sizeof(a.trail));
      if (!a.trailCount) {
        a.trail[0] = {a.latitude, a.longitude};
        a.trailCount = 1;
      } else {
        const TrailPoint& last = a.trail[a.trailCount - 1];
        const float northNm = (a.latitude - last.latitude) * 60.0f;
        const float eastNm = (a.longitude - last.longitude) *
            cosf(a.latitude * 0.0174532925f) * 60.0f;
        if (northNm * northNm + eastNm * eastNm >= 0.0025f) {
          if (a.trailCount == MAX_TRAIL_POINTS) {
            memmove(a.trail, a.trail + 1, sizeof(TrailPoint) * (MAX_TRAIL_POINTS - 1));
            --a.trailCount;
          }
          a.trail[a.trailCount++] = {a.latitude, a.longitude};
        }
      }
      break;
    }
    if (!a.trailCount) {
      a.trail[0] = {a.latitude, a.longitude};
      a.trailCount = 1;
    }
  }
  const String retryAfter = http.header("Retry-After");
  const String remaining = http.header("X-RateLimit-Remaining");
  const String rateRemaining = http.header("RateLimit-Remaining");
  http.end();
  body = "";

  next.receivedAtMs = millis();
  next.successCount = g_snapshot.successCount + 1;
  next.errorCount = g_snapshot.errorCount;
  next.rateLimitedCount = g_snapshot.rateLimitedCount;

  copyText(next.lastError, sizeof(next.lastError), "");

  float minAge = INFINITY, maxAge = 0.0f, sumAge = 0.0f;
  float sortedAge[MAX_AIRCRAFT];
  for (size_t i = 0; i < next.count; ++i) {
    const float age = next.aircraft[i].positionAgeSec;
    sortedAge[i] = age;
    if (age < minAge) minAge = age;
    if (age > maxAge) maxAge = age;
    sumAge += age;
  }
  for (size_t i = 1; i < next.count; ++i) {
    const float v = sortedAge[i];
    size_t j = i;
    while (j && sortedAge[j - 1] > v) { sortedAge[j] = sortedAge[j - 1]; --j; }
    sortedAge[j] = v;
  }
  const float medianAge = next.count ?
      (next.count & 1 ? sortedAge[next.count / 2] :
       (sortedAge[next.count / 2 - 1] + sortedAge[next.count / 2]) * 0.5f) : 0.0f;
  uint16_t classCount[(size_t)Kind::Count]{};
  uint16_t withType = 0, withCategory = 0, registrations = 0, descriptions = 0;
  for (size_t i = 0; i < next.count; ++i) {
    if (next.aircraft[i].registration[0]) ++registrations;
    if (next.aircraft[i].description[0]) ++descriptions;
    if (next.aircraft[i].type[0]) ++withType;
    if (next.aircraft[i].category[0]) ++withCategory;
    ++classCount[(uint8_t)classify(next.aircraft[i].type, next.aircraft[i].category)];
  }
  if (g_mutex) xSemaphoreTake(g_mutex, portMAX_DELAY);
  if (workerGeneration != generation) {
    xSemaphoreGive(g_mutex);
    LOG_PRINTF("[ADSB] discarded previous center=%s\n", airport.code());
    return false;
  }
  next.nextPollMs = next.receivedAtMs + g_pollIntervalMs;
  g_snapshot = next;
  /* 把当前呼号交给后台任务去查目的地机场, 不阻塞取数与界面 */
  {
    static char buf[MAX_AIRCRAFT][12];
    static const char* ptrs[MAX_AIRCRAFT];
    size_t n = 0;
    for (size_t i = 0; i < next.count && n < MAX_AIRCRAFT; ++i) {
      snprintf(buf[n], sizeof(buf[n]), "%s", next.aircraft[i].callsign);
      size_t len = strlen(buf[n]);
      while (len > 0 && buf[n][len - 1] == ' ') buf[n][--len] = '\0';
      if (!buf[n][0]) continue;
      ptrs[n] = buf[n];
      ++n;
    }
    route_lookup::updateTargets(ptrs, n);
  }
  xSemaphoreGive(g_mutex);
  LOG_PRINTF("[ADSB] response status=200 recv_ms=%lu elapsed_ms=%lu snapshot=%llu targets=%u age_min=%.1f age_median=%.1f age_avg=%.1f age_max=%.1f retry_after=%s remaining=%s rate_remaining=%s\n",
             (unsigned long)next.receivedAtMs, (unsigned long)(millis() - started),
             (unsigned long long)next.serverNow, (unsigned)next.count,
             next.count ? minAge : 0.0f, medianAge,
             next.count ? sumAge / next.count : 0.0f, maxAge,
             retryAfter.c_str(), remaining.c_str(), rateRemaining.c_str());
  LOG_PRINTF("[ADSB] fetch_task_stack_high_water=%u bytes\n",
             (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  LOG_PRINTF("[ADSB] registrations=%u descriptions=%u\n", registrations, descriptions);
  LOG_PRINTF("[ADSB] types: with_type=%u with_category=%u wide=%u narrow=%u regional=%u prop=%u light=%u heli=%u glider=%u uav=%u generic=%u\n",
      withType, withCategory, classCount[(int)Kind::Wide], classCount[(int)Kind::Narrow],
      classCount[(int)Kind::Regional], classCount[(int)Kind::Prop], classCount[(int)Kind::Light],
      classCount[(int)Kind::Helicopter], classCount[(int)Kind::Glider], classCount[(int)Kind::Uav], classCount[0]);
  if (next.successCount == 1) {
    char sizes[384]{};
    size_t used = 0;
    for (size_t i = 0; i < next.count && used + 20 < sizeof(sizes); ++i) {
      const auto& a = next.aircraft[i];
      bool seen = false;
      for (size_t j = 0; j < i; ++j) if (!strcmp(a.type,next.aircraft[j].type) &&
          !strcmp(a.category,next.aircraft[j].category)) { seen = true; break; }
      if (!seen) used += snprintf(sizes+used, sizeof(sizes)-used, " %s/%s=%u", a.type[0] ? a.type : "--",
          a.category[0] ? a.category : "--", symbolStyle(a.type,a.category).pixels);
    }
    LOG_PRINTF("[SYMBOL] observed_px%s\n",sizes);
  }
  return true;
}

void task(void*) {
  notBefore = millis();
  for (;;) {
    xSemaphoreTake(g_mutex,portMAX_DELAY);
    const uint32_t now = millis();
    if (workerGeneration != generation) {
      memset(&g_snapshot,0,sizeof(g_snapshot));
      workerGeneration = generation;
      g_snapshot.nextPollMs = (int32_t)(notBefore-now) > 0 ? notBefore : now;
    }
    const auto* airport = center;
    const int32_t wait = (int32_t)(g_snapshot.nextPollMs-now);
    xSemaphoreGive(g_mutex);
    if (wait > 0) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait));
      continue;
    }
    g_fetching = true;
    xSemaphoreTake(networkSlot,portMAX_DELAY);
    notBefore = millis() + 1500;
    fetchOnce(*airport);
    xSemaphoreGive(networkSlot);
    g_fetching = false;
  }
}
} // namespace

void setAirport(const airport_db::Airport* airport) {
  if (!airport) return;
  if (g_mutex) xSemaphoreTake(g_mutex,portMAX_DELAY);
  center = airport;
  ++generation;
  route_lookup::updateTargets(nullptr, 0);
  if (g_mutex) xSemaphoreGive(g_mutex);
  if (g_task) xTaskNotifyGive(g_task);
  LOG_PRINTF("[AIRPORT] center=%s/%s lat=%.6f lon=%.6f\n", airport->iata,airport->icao,airport->lat,airport->lon);
}

bool fetching() { return g_fetching; }
bool tryRouteWindow() {
  if (!networkSlot || g_fetching || xSemaphoreTake(networkSlot,0)!=pdTRUE) return false;
  bool ready=false;
  if (xSemaphoreTake(g_mutex,0)==pdTRUE) {
    ready = !g_fetching && generation==workerGeneration && !g_snapshot.lastError[0] &&
            (int32_t)(g_snapshot.nextPollMs-millis())>7500;
    xSemaphoreGive(g_mutex);
  }
  if (!ready) xSemaphoreGive(networkSlot);
  return ready;
}
void finishRoute(int status) {
  if (status>0) lastRouteResponse=millis();
  xSemaphoreGive(networkSlot);
}

SymbolStyle symbolStyle(const char* type, const char* category) {
  if (category && *category) {
    if (!strcmp(category,"A7")) return {Kind::Helicopter,13};
    if (!strcmp(category,"B1")) return {Kind::Glider,13};
    if (!strcmp(category,"B6")) return {Kind::Uav,11};
    if (*category == 'B' || *category == 'C') return {Kind::Generic,15};
  }
  if (type && *type) {
    const size_t n = strlen(type);
    for (const auto& group : groups) {
      for (const char* token = group.codes; *token; ) {
        const size_t len = strcspn(token," ");
        if (len == n && !memcmp(type,token,n)) return {group.cls, group.pixels};
        token += len;
        if (*token) ++token;
      }
    }
  }
  return {Kind::Generic,15};
}
AircraftClass classify(const char* type, const char* category) {
  return symbolStyle(type, category).cls;
}
const char* className(AircraftClass cls) {
  switch (cls) {
    case Kind::Wide: return "宽体飞机";
    case Kind::Narrow: return "窄体飞机";
    case Kind::Regional: return "支线喷气机";
    case Kind::Prop: return "涡桨飞机";
    case Kind::Light: return "轻型飞机";
    case Kind::Helicopter: return "直升机";
    case Kind::Glider: return "滑翔机";
    case Kind::Uav: return "UAV";
    default: return "其他机型";
  }
}

void begin() {
  if (!center) setAirport(airport_db::find("SJW"));
  if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
  if (!networkSlot) networkSlot=xSemaphoreCreateMutex();
  if (!g_mutex || !networkSlot || g_task) return;
  g_snapshot.nextPollMs = millis();
  BaseType_t ok = xTaskCreatePinnedToCore(task, "adsb_fetch", FETCH_TASK_STACK_BYTES, nullptr, 2, &g_task, 0);
  if (ok != pdPASS) {
    g_task = nullptr;
    copyText(g_snapshot.lastError, sizeof(g_snapshot.lastError), "task_create");
    LOG_PRINTLN("[ADSB] background task creation failed");
    return;
  }
  LOG_PRINTLN("[ADSB] source=adsb.fi v3, radius=80NM, TLS=CA bundle");
}

void copySnapshot(Snapshot& out) {
  if (!g_mutex) { out = Snapshot{}; return; }
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  if (workerGeneration == generation) out = g_snapshot;
  else memset(&out,0,sizeof(out));
  xSemaphoreGive(g_mutex);
  const float elapsed = out.receivedAtMs ? (millis() - out.receivedAtMs) / 1000.0f : 0.0f;
  size_t write = 0;
  for (size_t i = 0; i < out.count; ++i) {
    out.aircraft[i].positionAgeSec += elapsed;
    if (out.aircraft[i].positionAgeSec <= MAX_POSITION_AGE_SEC) {
      if (write != i) out.aircraft[write] = out.aircraft[i];
      ++write;
    }
  }
  out.count = write;
}

void setPollInterval(uint32_t intervalMs) {
  if (g_mutex) xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_pollIntervalMs = intervalMs ? intervalMs : POLL_MS;
  if (!g_mutex) return;
  /* 立即按新周期重排下一次取数, 不必等旧周期走完 */
  const uint32_t now = millis();
  const uint32_t due = now + g_pollIntervalMs;
  if (g_snapshot.httpStatus != 429 && (int32_t)(due - g_snapshot.nextPollMs) < 0) g_snapshot.nextPollMs = due;
  xSemaphoreGive(g_mutex);
  if (g_task) xTaskNotifyGive(g_task);
  LOG_PRINTF("[ADSB] poll interval set to %lu ms\n", (unsigned long)g_pollIntervalMs);
}
} // namespace radar_data
