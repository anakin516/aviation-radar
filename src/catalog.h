#pragma once

#include <Arduino.h>
#include <vector>

/*
 * 电台目录 (Radio Browser 公共 API)
 * 思路来源: leo-radio (https://github.com/leo0183/leo-radio, MIT)
 *   - 目录地址与查询参数沿用 Radio Browser 的公开接口
 *   - 频率解析算法 (从台名里认 FM 频率) 按 leo-radio 的思路重写为 C 版本
 * V1.0.9: 城市检索改为多级合并 (中文名 name= -> 英文/拼音 name= -> 省份 state=),
 *   全部无结果才回退全国热门/内置兜底, 并通过 FetchResult 告诉调用方命中情况。
 * V1.0.10: 增加 国家 -> 省 -> 市 层级与国家级广播:
 *   - 34 个省级行政区表 (标准全称/简称/英文 state), 城市表补充所属省份;
 *   - 城市检索改为配额合并: 市级 name= 配额 8 + 省级 name=<省简称> 配额 5,
 *     总数 12, 剩余名额先补市级再补省级, 仍不足再 state=<英文省名> 补充;
 *   - 新增 fetch_province / fetch_national_broadcast;
 *   - 选台编码复用 store::city_index() (NVS 键仍为 radio/city):
 *     0=自动定位, 1..199=城市, 200+省索引=省级 (200..233), 234=国家级 (V1.0.13 扩展编码, store 读取时迁移旧值)。
 */

struct RadioStation {
  String  name;        // 电台名 (可能是中文; 纯 HLS 台会带 "(HLS)" 标注)
  String  url;         // V1.0.15: MP3 兜底播放地址 (纯 HLS 台为空)
  String  hlsUrl;      // V1.0.15: HLS(m3u8) 优先播放地址 (纯 MP3 台为空)
  uint16_t freq;       // 频率, 单位 0.1MHz (deciHz); 0 = 台名里没写频率
  int     votes;       // 目录里的票数, 用于排序
};

struct GeoInfo {
  bool    ok = false;
  String  countryCode;   // 例如 "CN"
  String  cityCn;        // 例如 "北京"
  String  regionCn;      // 例如 "北京市"
};

namespace catalog {

/* 选台编码常量 (与 store::city_index 的 NVS 值一致) */
constexpr int kSelectAuto     = 0;
constexpr int kSelectProvBase = 200;   // V1.0.13: 200 + 省索引 (0..33) => 200..233 省级广播 (仅真省级台)
constexpr int kSelectNational = 234;    // V1.0.13: 国家级 (旧值 200 由 store::city_index 迁移)
constexpr int kSelectLocalBase = 235;   // V1.0.14: 235 + 省索引 (0..33) => 235..268 本省市台

/* 城市检索条件 (V1.0.10: 增加所属省份检索词) */
struct CityQuery {
  String cn;       // 中文城市名, 例如 "北京"
  String en;       // 英文/拼音检索词, 例如 "Beijing"
  String prov;     // 所属省份简称 (Radio Browser name= 检索), 例如 "广东"; 直辖市与 cn 相同
  String state;    // 省份英文 state 字段, 例如 "Guangdong Sheng"
};

/* 目录拉取结果 (V1.0.10) */
struct FetchResult {
  bool ok = false;         // out 非空
  bool cityHit = false;    // 市级检索命中
  bool provHit = false;    // 省级检索命中 (fetch_city 为省级补充命中; fetch_province 为省级命中)
  bool national = false;   // 回退到全国热门
  bool fallback = false;   // 回退到内置兜底电台
  bool hlsOnly = false;    // V1.0.14: 省级台只有 HLS (本版暂不支持), 未回退
  int  cityCount = 0;      // 市级检索原始命中数
  int  provCount = 0;      // 省级检索原始命中数
};

/* 城市表: 中文名 + 英文/拼音 + 所属省份简称 */
int         city_count();
const char* city_cn(int idx);
const char* city_search(int idx);   // 英文/拼音检索词, 空串表示"自动定位"

/* 省份表: 34 个省级行政区 (标准全称 / 简称 / 英文 state) */
int         province_count();
const char* province_name(int idx);   // 标准全称, 例如 "广东省" / "台湾省" / "香港特别行政区"
const char* province_short(int idx);  // 简称/检索词, 例如 "广东"
const char* province_state(int idx);  // 英文 state, 例如 "Guangdong Sheng"
int         province_index_by_name(const String& name);   // 全称/简称 -> 索引, 找不到 -1

/* 城市 <-> 省份 */
int city_province_index(int cityIdx);     // 城市索引 -> 省份索引, 无效 -1
int cities_in_province(int provIdx);      // 该省收录的城市个数
int city_in_province(int provIdx, int nth);  // 第 nth 个城市索引, 无 -1

/* 选台编码 (0 / 1..city_count()-1 / 200+省 / 234 / 235+省本省市台) 辅助 */
bool is_national_selection(int sel);
bool is_province_selection(int sel);
bool is_local_selection(int sel);         // V1.0.14: 235..268 本省市台
int  selection_province(int sel);         // 选台编码 -> 省份索引, 非省市 -1
String selection_label(int sel);          // 主界面顶栏显示标签 (本省市台 => "XX本地台")

/* 城市索引/中文名 -> 多级检索条件 */
CityQuery query_for_city_index(int idx);
CityQuery query_for_city_cn(const String& cityCn);

/* IP 定位 (ip-api.com) */
bool detect_geo(GeoInfo& out);

/* 中文城市名 -> 目录检索词 (例如 "北京" -> "Beijing"); 查不到返回空串 */
const char* search_term_for_city_cn(const String& cityCn);

/* V1.0.10 城市检索: 市级 name= (配额 8, 中文空则英文兜底) + 省级 name=<省简称> (配额 5),
 * 总数 12; 剩余名额先补市级再补省级; 仍不足用 state= 补充; 全空回退全国热门/内置电台。 */
bool fetch_city(const CityQuery& q, std::vector<RadioStation>& out, FetchResult& res);

/* V1.0.14 省级广播: 只放真正的省级台 (台名含省简称/省全称, 排除 "省简称+市/城市名" 城市台);
 * name=<省简称> + state=<省英文名> 中符合省级命名的条目合并去重; 无真省级台返回 false (不回退) */
bool fetch_province(int provIdx, std::vector<RadioStation>& out, FetchResult& res);

/* V1.0.14 本省市台: state=<省英文名> 拉取 (limit 50), 本省城市名白名单过滤、排除省级台、
 * 按 url 去重 (保留更正式台名)、台名以城市名开头优先, 输出最多 8 个; 无本地台返回 false */
bool fetch_local_province(int provIdx, std::vector<RadioStation>& out, FetchResult& res);

/* V1.0.14 UI 静态判断: 该省/地区是否有省级广播台 (河北/浙江/西藏/台湾/香港/澳门 = false),
 * 是否有本省市台 (直辖市与港澳 = false) */
bool province_has_broadcast(int provIdx);
bool province_has_local(int provIdx);

/* V1.0.10 国家级广播: name=CNR + 内置 CNR-1 中国之声 / 国际新闻 / 第一财经 */
bool fetch_national_broadcast(std::vector<RadioStation>& out, FetchResult& res);

/* 只拉全国热门 (失败回退内置电台) */
bool fetch_national(std::vector<RadioStation>& out, FetchResult* res = nullptr);

/* 旧接口: 拉取电台目录; citySearch 为空时按国家拉取 (保留兼容) */
bool fetch(const String& countryCode, const String& citySearch, std::vector<RadioStation>& out);

/* 兜底电台 (目录服务不可用时直接用) */
void fallback_stations(std::vector<RadioStation>& out);

/* 把用户自建电台 (网页面板添加) 追加到台列表末尾 */
void append_custom(std::vector<RadioStation>& out);

/* 按关键字搜电台 (Radio Browser), 供网页控制面板用 */
bool search(const String& term, std::vector<RadioStation>& out);

/* 从台名里解析 FM 频率, 返回 deciHz (870~1080), 解析不到返回 0 */
uint16_t parse_frequency(const char* text);

} // namespace catalog
