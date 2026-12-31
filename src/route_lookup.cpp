#include "route_lookup.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include "radar_tls.h"
#include <esp_heap_caps.h>
#include <string.h>

#include "log.h"
#include "radar_data.h"

namespace route_lookup {
namespace {
constexpr char API_HOST[] = "api.adsbdb.com";
constexpr uint32_t QUERY_GAP_MS = 900;      /* 约 67 次/分钟, 远低于官方 512 次/60 秒 */
constexpr uint32_t POSITIVE_TTL_MS = 30u * 60 * 1000;
constexpr uint32_t NEGATIVE_TTL_MS = 15u * 60 * 1000;
constexpr uint32_t BACKOFF_MIN_MS = 30000;
constexpr uint32_t BACKOFF_MAX_MS = 300000;
constexpr uint32_t ROUTE_TASK_STACK_BYTES = 16384;  /* TLS 握手在此任务栈上执行 */
constexpr size_t CALLSIGN_CAP = 12;

struct CacheEntry {
  char callsign[CALLSIGN_CAP];
  Route route;
  uint32_t expireMs;
  bool negative;
  bool used;
};

enum class Result : uint8_t { Hit, NotFound, Temporary };

CacheEntry g_cache[MAX_CACHE];
SemaphoreHandle_t g_mutex = nullptr;
TaskHandle_t g_task = nullptr;

char g_targets[MAX_TARGETS][CALLSIGN_CAP];
size_t g_targetCount = 0;

uint32_t g_lastQueryMs = 0;
uint32_t g_backoffMs = 0;
uint32_t g_backoffUntilMs = 0;
uint16_t g_queryCount = 0;
uint16_t g_hitCount = 0;
uint16_t g_missCount = 0;
uint16_t g_errorCount = 0;

void copyText(char* dst, size_t capacity, const char* src) {
  if (!capacity) return;
  size_t n = src ? strnlen(src, capacity - 1) : 0;
  if (n) memcpy(dst, src, n);
  dst[n] = '\0';
}

/* ADS-B 呼号清洗: 去首尾空白、转大写; 只接受 3~8 位字母数字, 其余视为无效。 */
bool normalizeCallsign(char* dst, size_t capacity, const char* src) {
  if (!dst || capacity < 2) return false;
  dst[0] = '\0';
  if (!src) return false;
  while (*src == ' ' || *src == '\t') ++src;
  size_t n = 0;
  for (; *src && *src != ' ' && *src != '\t'; ++src) {
    char c = *src;
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    if (n + 1 >= capacity) return false;
    dst[n++] = c;
  }
  dst[n] = '\0';
  /* 后面只允许空白 */
  while (*src == ' ' || *src == '\t') ++src;
  if (*src) { dst[0] = '\0'; return false; }
  return n >= 3 && n <= 8;
}

int32_t msLeft(uint32_t deadline) {
  return (int32_t)(deadline - millis());
}

/* 调用方必须已经持有 g_mutex (FreeRTOS 互斥量不可重入) */
bool cacheFindNoLock(const char* callsign, CacheEntry& out) {
  for (size_t i = 0; i < MAX_CACHE; ++i) {
    const CacheEntry& e = g_cache[i];
    if (!e.used || strcmp(e.callsign, callsign) != 0) continue;
    if (msLeft(e.expireMs) <= 0) continue;  /* 过期视为未命中 */
    out = e;
    return true;
  }
  return false;
}

void cacheStore(const char* callsign, const Route& route, bool negative) {
  if (!g_mutex) return;
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  CacheEntry* slot = nullptr;
  CacheEntry* oldest = &g_cache[0];
  for (size_t i = 0; i < MAX_CACHE; ++i) {
    if (!g_cache[i].used) { slot = &g_cache[i]; break; }
    if (strcmp(g_cache[i].callsign, callsign) == 0) { slot = &g_cache[i]; break; }
    if (msLeft(g_cache[i].expireMs) < msLeft(oldest->expireMs)) oldest = &g_cache[i];
  }
  if (!slot) slot = oldest;  /* 满了就淘汰最早过期的一条 */
  copyText(slot->callsign, sizeof(slot->callsign), callsign);
  slot->route = route;
  slot->negative = negative;
  slot->expireMs = millis() + (negative ? NEGATIVE_TTL_MS : POSITIVE_TTL_MS);
  slot->used = true;
  xSemaphoreGive(g_mutex);
}

/* 单次查询。只有网络/TLS/5xx/429 才返回 Temporary, 由调用方退避后重试且不写负缓存。 */
bool validIata(const char* code) {
  if (!code || strlen(code) != 3) return false;
  for (int i = 0; i < 3; ++i) if (code[i] < 'A' || code[i] > 'Z') return false;
  return true;
}

Result queryOnce(const char* callsign, Route& route, int& outStatus) {
  char url[96];
  snprintf(url, sizeof(url), "https://%s/v0/callsign/%s", API_HOST, callsign);
  outStatus = 0;

  static Endpoint endpoint;
  RadarTLS tls(endpoint);
  tls.setHandshakeTimeout(16);
  tls.useBuiltinCACertBundle();      /* 保持证书校验 */
  HTTPClient http;
  http.setTimeout(8000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (!http.begin(tls, url)) return Result::Temporary;
  http.addHeader("User-Agent", "AviationRadar/0.3");
  http.addHeader("Accept", "application/json");

  const uint32_t getStart = millis();
  const int status = http.GET();
  const uint32_t getMs = millis() - getStart;
  outStatus = status;
  Result result = Result::Temporary;
  uint32_t bodyMs = 0;
  uint32_t bytes = 0;
  if (status == HTTP_CODE_OK) {
    const uint32_t bodyStart = millis();
    const String body = http.getString();
    bodyMs = millis() - bodyStart;
    bytes = (uint32_t)body.length();
    JsonDocument doc;
    if (!deserializeJson(doc, body)) {
      const JsonObjectConst flight = doc["response"]["flightroute"].as<JsonObjectConst>();
      const char* returned = flight["callsign"] | "";
      const char* icao = flight["callsign_icao"] | "";
      const char* origin = flight["origin"]["iata_code"] | "";
      const char* dest = flight["destination"]["iata_code"] | "";
      result = Result::NotFound;
      if (!strcmp(callsign, returned) || !strcmp(callsign, icao)) {
        if (validIata(origin)) copyText(route.origin, sizeof(route.origin), origin);
        if (validIata(dest)) copyText(route.dest, sizeof(route.dest), dest);
        if (validIata(origin) || validIata(dest)) result = Result::Hit;
      }
    }
  } else if (status == HTTP_CODE_NOT_FOUND || status == HTTP_CODE_BAD_REQUEST) {
    /* 404 unknown callsign / 400 invalid callsign */
    result = Result::NotFound;
  }
  http.end();
  LOG_PRINTF("[ROUTE] timing callsign=%s status=%d get_ms=%lu body_ms=%lu bytes=%lu heap_free=%u largest=%u\n",
             callsign, status, (unsigned long)getMs, (unsigned long)bodyMs, (unsigned long)bytes,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  return result;
}

void bumpBackoff() {
  g_backoffMs = g_backoffMs ? g_backoffMs * 2 : BACKOFF_MIN_MS;
  if (g_backoffMs > BACKOFF_MAX_MS) g_backoffMs = BACKOFF_MAX_MS;
  g_backoffUntilMs = millis() + g_backoffMs;
}

void task(void*) {
  for (;;) {
    char callsign[CALLSIGN_CAP] = {0};
    /* 与 ADS-B 取数任务互斥: 两个 TLS 会话并发会把内部堆压到 70 KB 以下,
       软件加密路径变慢并长占 core 0, 实测会触发 IDLE0 任务看门狗复位。 */
    if (g_mutex && !radar_data::fetching() && WiFi.status() == WL_CONNECTED &&
        msLeft(g_backoffUntilMs) <= 0 && msLeft(g_lastQueryMs + QUERY_GAP_MS) <= 0) {
      /* 每轮都从目标列表里挑第一个还没有有效缓存 (或已过期) 的呼号 */
      xSemaphoreTake(g_mutex, portMAX_DELAY);
      for (size_t i = 0; i < g_targetCount; ++i) {
        CacheEntry entry{};
        if (!cacheFindNoLock(g_targets[i], entry)) {
          copyText(callsign, sizeof(callsign), g_targets[i]);
          break;
        }
      }
      xSemaphoreGive(g_mutex);

      if (callsign[0] && radar_data::tryRouteWindow()) {
        g_lastQueryMs = millis();
        Route route;
        int status = 0;
        const Result r = queryOnce(callsign, route, status);
        radar_data::finishRoute(status);
        ++g_queryCount;
        LOG_PRINTF("[ROUTE] query_ms=%lu heap_free=%u\n", (unsigned long)(millis() - g_lastQueryMs),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        if (r == Result::Hit) {
          ++g_hitCount;
          g_backoffMs = 0;
          cacheStore(callsign, route, false);
          LOG_PRINTF("[ROUTE] callsign=%s origin=%s dest=%s status=%d hit=%u miss=%u err=%u\n",
                     callsign, route.origin, route.dest, status, (unsigned)g_hitCount, (unsigned)g_missCount,
                     (unsigned)g_errorCount);
        } else if (r == Result::NotFound) {
          ++g_missCount;
          g_backoffMs = 0;
          cacheStore(callsign, Route{}, true);
          LOG_PRINTF("[ROUTE] callsign=%s dest=-- status=%d (no route) hit=%u miss=%u err=%u\n",
                     callsign, status, (unsigned)g_hitCount, (unsigned)g_missCount,
                     (unsigned)g_errorCount);
        } else {
          ++g_errorCount;
          bumpBackoff();
          LOG_PRINTF("[ROUTE] callsign=%s status=%d error backoff_ms=%lu err=%u\n",
                     callsign, status, (unsigned long)g_backoffMs, (unsigned)g_errorCount);
        }
        if ((g_queryCount % 16) == 0) {
          LOG_PRINTF("[ROUTE] stack_high_water=%u bytes targets_max=%u cache_max=%u queries=%u\n",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr), (unsigned)MAX_TARGETS,
                     (unsigned)MAX_CACHE, (unsigned)g_queryCount);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}
} // namespace

void updateTargets(const char* const* callsigns, size_t count) {
  if (!g_mutex) return;
  char next[MAX_TARGETS][CALLSIGN_CAP];
  size_t written = 0;
  for (size_t i = 0; i < count && written < MAX_TARGETS; ++i) {
    char trimmed[CALLSIGN_CAP];
    if (!normalizeCallsign(trimmed, sizeof(trimmed), callsigns[i])) continue;
    bool duplicate = false;
    for (size_t k = 0; k < written; ++k) {
      if (strcmp(next[k], trimmed) == 0) { duplicate = true; break; }
    }
    if (duplicate) continue;
    copyText(next[written], sizeof(next[written]), trimmed);
    ++written;
  }
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  memcpy(g_targets, next, sizeof(next));
  g_targetCount = written;
  xSemaphoreGive(g_mutex);
}

Route lookup(const char* callsign) {
  Route route;
  char key[CALLSIGN_CAP];
  if (!normalizeCallsign(key, sizeof(key), callsign) || !g_mutex || !g_task) return route;
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  CacheEntry entry{};
  if (cacheFindNoLock(key, entry)) {
    route = entry.route;
  } else {
    for (size_t i = 0; i < g_targetCount; ++i) {
      if (strcmp(g_targets[i], key) == 0) {
        route = Route{"...", "..."};
        break;
      }
    }
  }
  xSemaphoreGive(g_mutex);
  return route;
}

void begin() {
  if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
  if (!g_mutex || g_task) return;
  BaseType_t ok = xTaskCreatePinnedToCore(task, "route_lookup", ROUTE_TASK_STACK_BYTES, nullptr, 1,
                                          &g_task, 0);
  if (ok != pdPASS) {
    g_task = nullptr;
    LOG_PRINTLN("[ROUTE] task creation failed; destination column stays --");
    return;
  }
  LOG_PRINTLN("[ROUTE] adsbdb.com route lookup enabled (no key, certificate verified)");
}
} // namespace route_lookup
