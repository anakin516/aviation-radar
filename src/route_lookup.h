#pragma once

#include <Arduino.h>

/*
 * 目的地机场查询 (adsbdb.com 公开航路接口)
 *
 * 数据来源: GET https://api.adsbdb.com/v0/callsign/{CALLSIGN}
 *   官方说明: 免 key, 返回 {"response":{"flightroute":{"callsign":...,
 *   "origin":{...},"destination":{"iata_code":...,"icao_code":...,"name":...}}}}
 *   实测: 已知呼号 200; 未知呼号 404 {"response":"unknown callsign"}; 非法呼号 400。
 *   限速 (滚动 60 秒窗口): 512 次以上封 60 秒, 1024 次以上封 300 秒。
 *   官方另注明: 航路数据版权归 David Taylor 与 Jim Mason, 不得复制或并入其他数据库,
 *   因此这里只做按呼号查询并在本机显示, 不做批量导出。
 *
 * 全部网络访问都在独立 FreeRTOS 任务里完成, 不阻塞 UI、触摸或 adsb.fi 取数任务。
 * HTTPS 保持证书校验 (Arduino 内置 CA bundle), 不携带任何凭据。
 */

namespace route_lookup {

constexpr size_t MAX_TARGETS = 64;   /* 与 radar_data::MAX_AIRCRAFT 对齐 */
constexpr size_t MAX_CACHE = 96;     /* 大于目标上限, 避免缓存抖动导致重复查询 */

/* 每次取数后把当前呼号交给后台任务, 由它按限速逐个查询。 */
void updateTargets(const char* const* callsigns, size_t count);

/* 查询某个呼号的目的地 IATA: "..." 表示排队/查询中, "--" 表示无结果或失败。 */
struct Route {
  char origin[4] = "--";
  char dest[4] = "--";
};
Route lookup(const char* callsign);

void begin();

} // namespace route_lookup
