#include "radar.h"
#include "aircraft_photo.h"

#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include <string.h>

#include "board_lgfx.hpp"
#include "fw_version.h"
#include "fw_menu.h"
#include "gps_receiver.h"
#include "log.h"
#include "radar_data.h"
#include "route_lookup.h"
#include "store.h"
#include "ui_font.h"

extern LGFX lcd;

/*
 * Aviation Radar 界面层 (V0.6.0)
 *
 * 显示策略: 静态层只画一次, 动态层限制在雷达窗口内刷新, 数值字段按需更新。
 *   旧实现每 350 ms 整屏 fillScreen 重画, SPI 屏会露出背景色造成频闪 (已修复)。
 *
 * 字体: 英文/数字使用 Times New Roman, 中文使用微软雅黑, 由 tools/gen_font.py
 *   预先烘焙成点阵字库 (src/fonts), 运行时不做字体渲染。
 *
 * 目标符号: 依据数据源返回的真实字段分类 —— ADS-B category (A7 旋翼, B1 滑翔, B6 UAV) 优先, 其次用 ICAO 机型代号表区分喷气/涡桨通航;
 *   查不到的型号一律画通用飞机符号, 不猜机型。
 */

namespace radar {
namespace {
constexpr int SCREEN_W = 480, SCREEN_H = 320;
constexpr int HEADER_H = 28, FOOTER_Y = 290, FOOTER_H = 30;
constexpr int SCOPE_W = 336;
constexpr int SCOPE_H = FOOTER_Y - HEADER_H;
constexpr int CX = SCOPE_W / 2, CY = HEADER_H + SCOPE_H / 2;
constexpr int R = SCOPE_H / 2 - 11;  // 120 px, including room for the 10 px selection ring
static_assert(R + 10 < SCOPE_H / 2, "tick marks must clear navigation");
constexpr uint32_t FRAME_MS = 250;
using airport_db::Airport;
const Airport* station = nullptr;
gps::Reading position;
gps::Follow follow;
bool gpsEnabled = false, gpsSaveError = false;
const Airport* candidate = nullptr;
bool editing = false, saveFailed = false, airportCheck = false;
char entry[5]{};
char stationLabel[16]{}, flightTitle[48]{};
void setStation(const Airport* a) {
  station = a;
  snprintf(stationLabel,sizeof(stationLabel),"%s%s%s",a->iata,
           *a->iata && *a->icao ? " / " : "",a->icao);
  snprintf(flightTitle,sizeof(flightTitle),"%s 实时周边进离港",a->code());
  radar_data::setAirport(a);
}
constexpr uint16_t BG = 0x0008, PANEL = 0x0841, GRID = 0x12A5;
constexpr uint16_t GRID_DIM = 0x0943, TEXT = 0xBDF7;
/* 雷达区使用克制的绿色荧光配色, 与右侧信息栏区分开 */
constexpr uint16_t SCOPE_BG = 0x0000, PHOSPHOR = 0x0041;
constexpr uint16_t SCOPE_RING = 0x054B, RING_EDGE = 0x0346;
constexpr uint16_t INNER_RING = 0x0306, INNER_EDGE = 0x0224;
constexpr uint16_t AXIS = 0x0204, SCOPE_DIM = 0x0122;
constexpr uint16_t SCOPE_TEXT = 0x56D1, MINOR_TEXT = 0x34CA;
constexpr uint16_t SWEEP_BRIGHT = 0xAFF7;
constexpr uint16_t SWEEP_TRAIL[] = {0x068C,0x054A,0x0468,0x03A7,0x0306,0x0265,
                                     0x0204,0x01A3,0x0163,0x0122,0x00E2,0x00A1};
constexpr uint16_t CYAN = 0x07FF, AMBER = 0xFDE0;
constexpr uint16_t PANEL_BG = 0x0020;
constexpr uint16_t SELECTED = 0xFFFF;

/* 动态窗口: 扫描线与目标全部落在这个矩形内 (覆盖整个雷达圆 + 下方横幅)。 */
constexpr int DYN_X = 0, DYN_Y = HEADER_H, DYN_W = SCOPE_W, DYN_H = SCOPE_H;

/* SJW/ZBSJ 跑道: 公开资料 (Wikipedia) 记录为单跑道 15/33, 3400 m x 45 m。
   3400 m = 1.85 NM, 在 40 NM 量程下只有约 6 px, 为了能看清这里按最小可见长度
   放大绘制, 朝向 (150 度/330 度) 与跑道号是真实的, 长度是示意放大的。 */
constexpr float RUNWAY_BEARING = 150.0f;
constexpr int RUNWAY_HALF_LEN = 27;
constexpr int RUNWAY_HALF_W = 2;

enum class Page : uint8_t { Scope, List, Flights, Settings, Details };
Page page = Page::Scope;
uint8_t rangeIndex = 2;
constexpr float RANGES_NM[] = {10.0f, 20.0f, 40.0f, 80.0f};
uint32_t lastFrame = 0;
float sweepDeg = 0.0f;
constexpr int TAB_W = SCREEN_W / 4;
constexpr Page tabs[] = {Page::Scope, Page::List, Page::Flights, Page::Settings};
constexpr const char* tabText[] = {"雷达", "列表", "进出港", "设置"};
constexpr int HIT_PX = 22;
struct Hit { int x, y; char hex[8]; };
Hit drawn[radar_data::MAX_AIRCRAFT];
size_t drawnCount = 0;
bool selectionDirty = false;
uint32_t lastScopeUp = 0;

// Screen coordinates of the last committed frame. Later entries were painted on top.
int nearest(const Hit* hits, size_t count, int x, int y) {
  int best = -1, bestD2 = HIT_PX * HIT_PX;
  for (size_t i = 0; i < count; ++i) {
    const int dx = hits[i].x - x, dy = hits[i].y - y;
    const int d2 = dx*dx + dy*dy;
    if (d2 <= bestD2) { bestD2 = d2; best = (int)i; }
  }
  return best;
}
const char* displayId(const radar_data::Aircraft& a) {
  if (a.callsign[0]) return a.callsign;
  return a.registration[0] ? a.registration : a.icao24;
}
struct Gesture {
  bool down = false, scrollable = false, dragging = false;
  int x = 0, y = 0, lastY = 0;
  bool scope = false, stable = false, replaying = false;
  uint32_t started = 0;
  char candidate[8]{};
};
Gesture touch;
bool waitRelease = false;
char selectedHex[8] = "";

radar_data::Snapshot g_view{};

LGFX_Sprite g_scopeSprite(&lcd), g_scopeFrame(&lcd);
bool g_frameReady = false;
bool g_spriteReady = false;
LGFX_Sprite g_settingsSprite(&lcd);
bool g_settingsSpriteReady = false;
bool g_staticDirty = true;
bool g_scopeDirty = true;
char g_scopeBanner[48] = "";
char g_settingsStatusCache[80] = "";
uint32_t g_settingsRenderMs = 0;

constexpr int FIELD_SLOTS = 64;
char g_fieldCache[FIELD_SLOTS][26];
int g_fieldWidth[FIELD_SLOTS];

/* ---------------- 设置项 (引导确认仅在本页有效) ---------------- */

enum SettingIndex : int {
  SET_AIRPORT = 0,
  SET_GPS_FOLLOW,
  SET_GPS_STATUS,
  SET_NEAREST,
  SET_RANGE,
  SET_FILTER,
  SET_TRAIL,
  SET_LABEL,
  SET_SWEEP,
  SET_INTERVAL,
  SET_BRIGHTNESS,
  SET_NETWORK,
  SET_ABOUT,
  SET_SOURCE,   /* 只读: 数据来源署名 (adsb.fi 与 adsbdb 的使用条款要求标注) */
  SET_BOOT,
  SET_COUNT,
};

constexpr int SET_ROW_H = 42;          /* 触控行高, 保证手指点得准 */
constexpr int SET_VIEW_TOP = 32;       /* 第一行顶部 */
constexpr int SET_VIEW_H = 256;        /* 可视高度 (32..288) */
constexpr int SET_SLOT0 = 48;
static_assert(SET_SLOT0 + SET_COUNT <= FIELD_SLOTS, "settings cache capacity");
static_assert(SET_VIEW_TOP + SET_VIEW_H <= FOOTER_Y, "settings must clear navigation");
constexpr uint32_t BOOT_WINDOW_MS = 3000;
bool bootArmed = false;
uint32_t bootTapMs = 0;
char bootError[72]{};

uint8_t g_filter = 0;                  /* 0 全部 / 1 空中 / 2 有呼号 */
bool g_trail = true;
bool g_callsignLabel = false;
bool g_sweep = true;
uint8_t g_intervalIndex = 0;           /* 0=15s 1=30s 2=60s */
uint8_t g_brightnessLevel = 1;         /* 0 低 1 中 2 高 */
uint8_t g_networkView = 0;             /* 0 SSID 1 IP */
int g_settingsScroll = 0;
bool g_settingsDirty = true;
uint32_t g_settingsRefreshMs = 0;

constexpr uint32_t INTERVALS_MS[3] = {15000, 30000, 60000};
constexpr uint8_t BRIGHTNESS_PERCENT[3] = {30, 60, 100};

enum FieldSlot : int {
  F_COUNT = 0,
  F_CALLSIGN,
  F_ALT,
  F_SPD,
  F_HDG,
  F_AGE,
  F_NET,
  F_WIFI,
  F_RANGE,

};

void resetFieldCaches() {
  for (int i = 0; i < FIELD_SLOTS; ++i) {
    g_fieldCache[i][0] = '\0';
    g_fieldWidth[i] = 0;
  }
}

void labelCn(LovyanGFX& g, int x, int y, const char* value, uint16_t fg = TEXT,
             uint16_t bg = BG, uint8_t size = uifont::FONT_SMALL) {
  uifont::draw(g, x, y, value, fg, bg, size);
}

/* 数值字段: 内容变化时才擦除并重画这一小块, 字号由调用方指定。 */
void putValue(LovyanGFX& g, int slot, int x, int y, int w, const char* value, uint8_t size,
              uint16_t fg = TEXT, uint16_t bg = PANEL_BG, bool force = false) {
  if (slot < 0 || slot >= FIELD_SLOTS) return;
  if (!force && strcmp(g_fieldCache[slot], value) == 0) return;
  g.fillRect(x, y, w, size + 4, bg);
  uifont::draw(g, x, y, value, fg, bg, size);
  strncpy(g_fieldCache[slot], value, sizeof(g_fieldCache[slot]) - 1);
  g_fieldCache[slot][sizeof(g_fieldCache[slot]) - 1] = '\0';
}

/* 右对齐数值: 以 rightX 为右边界, 数值变化时才重画。 */
void putValueRight(LovyanGFX& g, int slot, int rightX, int y, const char* value, uint8_t size,
                   uint16_t fg = TEXT, uint16_t bg = PANEL_BG, bool force = false) {
  if (slot < 0 || slot >= FIELD_SLOTS) return;
  if (!force && strcmp(g_fieldCache[slot], value) == 0) return;
  const int textWidth = uifont::width(value, size);
  const int x = rightX - textWidth;
  const int clearWidth = textWidth > g_fieldWidth[slot] ? textWidth : g_fieldWidth[slot];
  g.fillRect(rightX - clearWidth - 2, y, clearWidth + 4, size + 4, bg);
  uifont::draw(g, x, y, value, fg, bg, size);
  strncpy(g_fieldCache[slot], value, sizeof(g_fieldCache[slot]) - 1);
  g_fieldCache[slot][sizeof(g_fieldCache[slot]) - 1] = '\0';
  g_fieldWidth[slot] = textWidth;
}

/* 呼号过长时截断并加省略号, 避免越界压到别的字段。 */
void truncateCallsign(char* dst, size_t capacity, const char* src) {
  const size_t limit = capacity - 4;  /* 留出省略号 (3 字节 UTF-8) + 结尾 0 */
  size_t len = strlen(src);
  if (len <= limit) {
    strncpy(dst, src, capacity - 1);
    dst[capacity - 1] = '\0';
    return;
  }
  size_t cut = limit;
  while (cut > 0 && ((unsigned char)src[cut] & 0xC0) == 0x80) --cut;  /* 回退到字符边界 */
  memcpy(dst, src, cut);
  dst[cut] = 0;
  strlcat(dst, "…", capacity);
}

const char* pageTitle() {
  switch (page) {
    case Page::Scope: return "航空雷达";
    case Page::List: return "航班列表";
    case Page::Flights: return flightTitle;
    case Page::Details: return "航班详情";
    case Page::Settings: return "雷达设置";
  }
  return "AVIATION RADAR";
}

/* ---------------- 目标机型分类 ---------------- */

using radar_data::AircraftClass;
using radar_data::classify;
using radar_data::symbolStyle;
using radar_data::SymbolStyle;
using radar_data::className;

/* 高度分色 (传统管制配色): 低空绿, 中空黄, 高空红, 未知用浅灰蓝 */
uint16_t altitudeColor(const radar_data::Aircraft& a) {
  if (!a.hasAltitude) return 0x9AD5;
  if (a.altitudeFt < 10000.0f) return 0x07E0;
  if (a.altitudeFt < 25000.0f) return 0xFFE0;
  return 0xF800;
}

/* ---------------- 雷达区静态图形 ---------------- */

void drawRunway(LovyanGFX& g, int cx, int cy) {
  if (strcmp(station->icao,"ZBSJ")) {
    g.drawCircle(cx,cy,5,AMBER);
    g.fillCircle(cx,cy,2,AMBER);
    labelCn(g,cx+7,cy+4,station->code(),AMBER,BG,uifont::FONT_SMALL);
    return;
  }
  const float rad = RUNWAY_BEARING * 0.0174532925f;
  const float fx = sinf(rad), fy = -cosf(rad);      /* 朝 150 度 (右下) */
  const float rx = cosf(rad), ry = sinf(rad);        /* 跑道横向 */

  for (int side = -1; side <= 1; side += 2) {
    const float ox = rx * side * RUNWAY_HALF_W, oy = ry * side * RUNWAY_HALF_W;
    g.drawLine((int)(cx - fx * RUNWAY_HALF_LEN + ox), (int)(cy - fy * RUNWAY_HALF_LEN + oy),
               (int)(cx + fx * RUNWAY_HALF_LEN + ox), (int)(cy + fy * RUNWAY_HALF_LEN + oy), 0x9E7F);
  }
  /* 跑道端头的门槛线 */
  for (int end = -1; end <= 1; end += 2) {
    const float bx = cx + fx * RUNWAY_HALF_LEN * end, by = cy + fy * RUNWAY_HALF_LEN * end;
    g.drawLine((int)(bx - rx * RUNWAY_HALF_W), (int)(by - ry * RUNWAY_HALF_W),
               (int)(bx + rx * RUNWAY_HALF_W), (int)(by + ry * RUNWAY_HALF_W), 0xFDE0);
  }
  /* 中线虚线 */
  for (int t = -RUNWAY_HALF_LEN + 4; t < RUNWAY_HALF_LEN - 3; t += 6) {
    g.drawLine((int)(cx + fx * t), (int)(cy + fy * t),
               (int)(cx + fx * (t + 3)), (int)(cy + fy * (t + 3)), 0x7BEF);
  }
  /* 跑道号: 15 在 150 度端 (右下), 33 在 330 度端 (左上) */
  const int n15x = (int)(cx + fx * (RUNWAY_HALF_LEN + 8)), n15y = (int)(cy + fy * (RUNWAY_HALF_LEN + 8));
  const int n33x = (int)(cx - fx * (RUNWAY_HALF_LEN + 9)), n33y = (int)(cy - fy * (RUNWAY_HALF_LEN + 9));
  labelCn(g, n15x, n15y - 6, "15", 0xFDE0, BG, uifont::FONT_SMALL);
  labelCn(g, n33x, n33y - 6, "33", 0xFDE0, BG, uifont::FONT_SMALL);
  g.fillCircle(cx, cy, 3, AMBER);
  labelCn(g, cx + 7, cy + 4, station->code(), AMBER, BG, uifont::FONT_SMALL);
}

void drawScopeStatic(LovyanGFX& g, int offX, int offY, const char* banner) {
  const int cx = CX - offX, cy = CY - offY;
  g.fillRect(DYN_X - offX, DYN_Y - offY, DYN_W, DYN_H, SCOPE_BG);
  // Draw filled annuli once to avoid the gaps between consecutive outline circles.
  for (int q = 4; q >= 1; --q) {
    const int r = R*q/4;
    g.fillCircle(cx,cy,r+1,q == 4 ? RING_EDGE : INNER_EDGE);
    g.fillCircle(cx,cy,r,q == 4 ? SCOPE_RING : INNER_RING);
    if (q == 4) g.fillCircle(cx,cy,r-1,RING_EDGE);
    g.fillCircle(cx,cy,r-(q == 4 ? 2 : 1),PHOSPHOR);
  }
  const int d = (int)lroundf((R-2) * 0.70710678f);
  g.drawLine(cx-d, cy-d, cx+d, cy+d, SCOPE_DIM);
  g.drawLine(cx-d, cy+d, cx+d, cy-d, SCOPE_DIM);
  g.fillRect(cx-R+2,cy-1,2*R-3,2,AXIS);
  g.fillRect(cx-1,cy-R+2,2,2*R-3,AXIS);
  for (int deg = 0; deg < 360; deg += 5) {
    const float a = deg * 0.0174532925f;
    const float dx = sinf(a), dy = -cosf(a);
    const bool major = deg%30 == 0, mid = deg%10 == 0;
    const int end = R + (major ? 9 : mid ? 6 : 4);
    for (int k = 0; k <= (major ? 1 : 0); ++k) {
      const int x = cx + lroundf(k*dy), y = cy - lroundf(k*dx);
      g.drawLine(x+lroundf((R+2)*dx), y+lroundf((R+2)*dy), x+lroundf(end*dx), y+lroundf(end*dy),
                 major ? 0x77D5 : mid ? SCOPE_RING : RING_EDGE);
    }
    if (!major || deg%180 == 0) continue;
    char bearing[5];
    snprintf(bearing, sizeof(bearing), "%03d", deg);
    const int x = cx + lroundf(146*dx) - uifont::width(bearing,16)/2;
    const int y = constrain(cy + (int)lroundf(146*dy) - 10, cy-SCOPE_H/2+1, cy+SCOPE_H/2-22);
    labelCn(g, x, y, bearing, deg%90 == 0 ? SCOPE_TEXT : MINOR_TEXT);
  }
  char text[20];
  snprintf(text,sizeof(text),"R %g NM",(double)RANGES_NM[rangeIndex]);
  labelCn(g,cx-161,cy-127,text,SCOPE_TEXT);
  snprintf(text,sizeof(text),"%g NM/div",(double)RANGES_NM[rangeIndex]/4);
  labelCn(g,cx-161,cy+106,text,MINOR_TEXT);

  drawRunway(g, cx, cy);

  if (banner && banner[0]) {
    const int bx = cx - 111, by = cy + R / 2 - 10;
    g.fillRoundRect(bx, by, 222, 20, 4, PANEL);
    const int width = uifont::width(banner, uifont::FONT_SMALL);
    labelCn(g, bx + (222 - width) / 2, by + 2, banner, 0x8410, PANEL, uifont::FONT_SMALL);
  }
}

void refreshScopeSprite() {
  if (g_spriteReady) drawScopeStatic(g_scopeSprite, DYN_X, DYN_Y, g_scopeBanner);
  g_scopeDirty = false;
}

/* ---------------- 目标符号 ---------------- */

// Normalised half profile: f is forward and s is distance from the fuselage.
// Four sub-pixel samples smooth the thin leading and trailing edges after rotation.
bool onAirframe(AircraftClass kind, int f, int s) {
  if (abs(f) > 100 || s > 100) return false;
  switch (kind) {
    case AircraftClass::Helicopter:
      return (s*s*2 + (f-24)*(f-24) < 3750) || (s < 11 && f < 10) ||
             (abs(f-10) < 11 && s < 100) || (f < -72 && s < 31);
    case AircraftClass::Glider:
      return (s < 10 && f > -86 && f < 80) || abs(f - 22 + s/8) < 10 ||
             (s < 34 && abs(f+73) < 9);
    case AircraftClass::Uav:
      return (s < 15 && f > -60) || (abs(2*s-abs(f)*2) < 23 && s < 76) ||
             ((s-66)*(s-66) + (abs(f)-66)*(abs(f)-66) < 480);
    case AircraftClass::Light:
    case AircraftClass::Prop:
      return (s < 13 && f < 96) || abs(f-16) < 16 || (f < -65 && f > -90 && s < 42) ||
             (kind == AircraftClass::Prop && s > 33 && s < 49 && f > -9 && f < 58);
    case AircraftClass::Generic:
      return (s < 12 && f > -94) || (s < 81 && abs(f+s/4) < 12) ||
             (s < 34 && abs(f+75+s/3) < 10);
    default: {
      const bool wide = kind == AircraftClass::Wide;
      const int width = wide ? 15 : 13;
      const int wing = f + (kind == AircraftClass::Regional ? s/3 : s*55/100);
      return (s < width && f < 102 - s*s/8 && f > -100 + s*s/6) ||
             (s < (wide ? 99 : 92) && wing >= -12 + s/8 && wing <= 34 - s/6) ||
             (s < 40 && abs(f + 68 + s/2) < 11) ||
             (wide && s >= 38 && s <= 52 && f >= -16 && f <= 28);
    }
  }
}

int ringSize(SymbolStyle style) { return (style.pixels+1)/2 + 2; }

void drawSymbol(LovyanGFX& g, int cx, int cy, float heading, SymbolStyle style, uint16_t color) {
  const float a = heading * 0.0174532925f;
  const int sn = lroundf(3200*sinf(a)/style.pixels), cs = lroundf(3200*cosf(a)/style.pixels);
  const int radius = (style.pixels+1)/2 + 1;
  const uint16_t dim = (color & 0xF7DE) >> 1;
  const uint16_t shades[5] = {0, (uint16_t)((dim & 0xF7DE) >> 1), dim,
                              (uint16_t)(dim + ((dim & 0xF7DE) >> 1)), color};
  for (int y = -radius; y <= radius; ++y) {
    for (int x = -radius; x <= radius; ++x) {
      const int forward = 4*(x*sn-y*cs), side = 4*(x*cs+y*sn);
      int n = 0;
      for (int u : {-1,1}) for (int v : {-1,1})
        n += onAirframe(style.cls, (forward+u*sn-v*cs)/64, abs(side+u*cs+v*sn)/64);
      if (n) g.drawPixel(cx+x,cy+y,shades[n]);
    }
  }
}

// Local USB acceptance test: sample both modes without changing user settings.
struct ScopeCheck {
  bool active = false, savedSweep = false;
  int frames = 0;
  uint32_t sum = 0, worst = 0;
  uint16_t* pixels = nullptr;
  size_t sent = 0;
  uint32_t nextChunk = 0;
  void stop() {
    if (!active) return;
    active = false;
    g_sweep = savedSweep;
    g_scopeDirty = true;
  }
  void sample(uint32_t elapsed) {
    if (!active) return;
    sum += elapsed;
    if (elapsed > worst) worst = elapsed;
    if (g_sweep && frames == 3 && g_frameReady) {
      const size_t size = DYN_W*DYN_H*sizeof(uint16_t);
      pixels = (uint16_t*)ps_malloc(size);
      if (pixels) memcpy(pixels,g_scopeFrame.getBuffer(),size);
    }
    if (++frames == 8) {
      LOG_PRINTF("[SCOPE] test sweep=%d n=%d avg_ms=%.2f max_ms=%lu targets=%u\n",
                 g_sweep,frames,sum/8.0,(unsigned long)worst,(unsigned)drawnCount);
      if (g_sweep) stop();
      else { frames = 0; sum = worst = 0; g_sweep = true; }
    }
  }
  // Emit a copy of only the radar sprite in bounded chunks via the log queue.
  void pump() {
    if (active || !pixels || (int32_t)(millis()-nextChunk)<0) return;
    nextChunk = millis()+42;
    constexpr size_t total = DYN_W*DYN_H;
    char line[352];
    int pos = snprintf(line,sizeof(line),"[PIX] %u ",(unsigned)sent);
    while (sent<total && pos<340) {
      uint16_t raw = pixels[sent++];
      int n=1;
      while (sent<total && pixels[sent]==raw && n<255) { ++sent; ++n; }
      pos += snprintf(line+pos,sizeof(line)-pos,"%02X%04X",n,(unsigned)__builtin_bswap16(raw));
    }
    line[pos++]='\n'; line[pos]=0;
    LOG_PRINT(line);
    if (sent==total) { free(pixels); pixels=nullptr; LOG_PRINTLN("[SCOPE] capture complete"); }
  }
} scopeCheck;

void drawDynamicScope(const radar_data::Snapshot& data, int chosen) {
  const uint32_t start = millis();
  LovyanGFX& g = g_frameReady ? static_cast<LovyanGFX&>(g_scopeFrame) : lcd;
  const int ox = g_frameReady ? DYN_X : 0, oy = g_frameReady ? DYN_Y : 0;
  const int cx = CX - ox, cy = CY - oy;
  g.setClipRect(DYN_X - ox, DYN_Y - oy, DYN_W, DYN_H);
  if (g_spriteReady) g_scopeSprite.pushSprite(&g, DYN_X - ox, DYN_Y - oy);
  else drawScopeStatic(g, ox, oy, g_scopeBanner);
  if (g_sweep) {
    for (int i = 12; i >= 0; --i) {
      const float rad = (sweepDeg - 1.25f*i) * 0.0174532925f;
      g.drawLine(cx, cy, cx + lroundf(R*sinf(rad)), cy - lroundf(R*cosf(rad)),
                 i ? SWEEP_TRAIL[i-1] : SWEEP_BRIGHT);
    }
  }
  auto local = [&](float lat, float lon) {
    auto pt = projectTarget(lat, lon, station->lat, station->lon, RANGES_NM[rangeIndex]);
    pt.x -= ox; pt.y -= oy;
    return pt;
  };
  auto inside = [&](MapPoint p) {
    const int dx = p.x - cx, dy = p.y - cy;
    return dx*dx + dy*dy <= R*R;
  };
  MapPoint points[radar_data::MAX_AIRCRAFT];
  SymbolStyle styles[radar_data::MAX_AIRCRAFT];
  int shown = 0;
  for (size_t i = 0; i < data.count; ++i) {
    const auto& a = data.aircraft[i];
    styles[i] = symbolStyle(a.type,a.category);
    points[i] = local(a.latitude, a.longitude);
    if (!inside(points[i])) continue;
    ++shown;
    for (int k = 1; g_trail && k < a.trailCount; ++k) {
      auto p = local(a.trail[k-1].latitude, a.trail[k-1].longitude);
      auto q = local(a.trail[k].latitude, a.trail[k].longitude);
      if (!inside(p) || !inside(q)) continue;
      const int level = k*255/a.trailCount;
      g.drawLine(p.x,p.y,q.x,q.y, (int)i == chosen ? 0x7BEF :
                 level < 90 ? 0x0840 : level < 170 ? 0x04A0 : 0x07C0);
    }
  }
  // Hide inner annotations when their ink would touch an aircraft.
  auto annotation = [&](int x, int y, const char* text) {
    const int half = uifont::width(text, 16)/2;
    for (size_t k = 0; k < data.count; ++k) {
      if (!inside(points[k])) continue;
      const int rad = ringSize(styles[k]);
      if (abs(points[k].x-x) < rad + half + 2 && abs(points[k].y-y) < rad + 11) return;
    }
    g.fillRect(x-half-1,y-9,2*half+3,19,PHOSPHOR);
    labelCn(g,x-half,y-10,text,SCOPE_TEXT);
  };
  annotation(cx, cy-R+14, "000");
  annotation(cx, cy+R-14, "180");
  char halfRange[24];
  snprintf(halfRange,sizeof(halfRange),"%g NM", (double)RANGES_NM[rangeIndex]/2);
  annotation(cx-58,cy-40,halfRange);
  drawnCount = 0;
  // Draw the selected symbol last so trails and sweep cannot cover it.
  for (int j = 0; j <= (int)data.count; ++j) {
    if (j == chosen) continue;
    const int i = j == (int)data.count ? chosen : j;
    if (i < 0 || !inside(points[i])) continue;
    const auto& a = data.aircraft[i];
    const int x = points[i].x, y = points[i].y;
    if (a.icao24[0]) {
      Hit& h = drawn[drawnCount++];
      h.x = x + ox; h.y = y + oy;
      strlcpy(h.hex, a.icao24, sizeof(h.hex));
    }
    const uint16_t color = i == chosen ? SELECTED : altitudeColor(a);
    const int ring = ringSize(styles[i]);
    if (a.hasTrack) drawSymbol(g, x, y, a.trackDeg, styles[i], color);
    else g.drawCircle(x,y,ring-3,color);  // unknown heading: do not invent a bearing
    if (i != chosen) continue;
    g.drawCircle(x,y,ring,CYAN);
    if (!g_callsignLabel) continue;
    const char* tag = displayId(a);
    const int w = uifont::width(tag, uifont::FONT_SMALL) + 6;
    // Try both sides at three heights. Skip the label if all would cover traffic.
    bool placed = false;
    const int gap = ring + 6;
    for (int dy : {-gap-13, gap-7, -10}) {
      for (int side : {1,-1}) {
        const int left = side == 1 ? x + gap : x - gap - w, top = y + dy;
        auto overlaps = [&](int tx,int ty,int rx,int ry) {
          return left < tx+rx && left+w > tx-rx && top < ty+ry && top+21 > ty-ry;
        };
        if (left < 3 || top < cy-SCOPE_H/2+2 || left+w > SCOPE_W-3 || top+21 > cy+SCOPE_H/2-2 ||
            overlaps(cx,cy,37,42) || overlaps(cx,cy-R+14,15,11) || overlaps(cx,cy+R-14,15,11) ||
            overlaps(cx-R-23,cy,15,11) || overlaps(cx+R+23,cy,15,11)) continue;
        bool busy = overlaps(cx-58,cy-40,26,11);
        for (int deg = 30; deg < 360 && !busy; deg += 30) {
          if (deg%90 == 0) continue;
          const float a = deg * 0.0174532925f;
          busy = overlaps(cx+lroundf(146*sinf(a)),cy-lroundf(146*cosf(a)),16,13);
        }
        for (size_t k = 0; k < data.count && !busy; ++k) {
          const int other = ringSize(styles[k]);
          if (inside(points[k])) busy = overlaps(points[k].x,points[k].y,other,other);
        }
        if (busy) continue;
        g.drawLine(x + side*ring, y, x + side*gap, top+10, CYAN);
        g.fillRoundRect(left,top,w,21,3,SCOPE_BG);
        labelCn(g,left+3,top,tag,SELECTED);
        placed = true;
        break;
      }
      if (placed) break;
    }
  }
  g.setClipRect(0,0,g.width(),g.height());
  if (g_frameReady) g_scopeFrame.pushSprite(DYN_X,DYN_Y);
  scopeCheck.sample(millis()-start);
  static uint32_t logged = 0;
  if (!logged || start-logged >= 10000) {
    LOG_PRINTF("[SCOPE] radius=%d range=%g visible=%d frame_ms=%lu buffered=%d sweep=%d\n",
               R, (double)RANGES_NM[rangeIndex], shown, (unsigned long)(millis()-start), g_frameReady, g_sweep);
    logged = start;
  }
}

/* ---------------- 页头 / 信息栏 / 底栏 ---------------- */

void drawHeaderStatic() {
  lcd.fillRect(0, 0, SCREEN_W, HEADER_H, PANEL);
  labelCn(lcd, 6, 3, pageTitle(), CYAN, PANEL, uifont::FONT_BODY);
  if (page == Page::Scope || page == Page::Settings) lcd.drawRoundRect(420, 2, 55, 24, 4, GRID);
  else labelCn(lcd, 414, 4, "UTC+8", TEXT, PANEL);
}

void drawInfoPanelStatic() {
  lcd.fillRect(SCOPE_W, HEADER_H, SCREEN_W - SCOPE_W, SCOPE_H, PANEL_BG);
  lcd.drawFastVLine(SCOPE_W, HEADER_H, SCOPE_H, 0x0182);
  lcd.setClipRect(SCOPE_W, HEADER_H, SCREEN_W - SCOPE_W, SCOPE_H);
  /* 左列 x=344, 右列 x=410, 面板右边界 472, 所有内容留 8 px 内边距。 */
  labelCn(lcd, 344, 34, stationLabel, AMBER, PANEL_BG, uifont::FONT_SMALL);
  lcd.drawFastHLine(344, 52, 128, GRID_DIM);
  labelCn(lcd, 344, 56, "空域目标", CYAN, PANEL_BG, uifont::FONT_SMALL);
  labelCn(lcd, 344, 78, "数量", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  lcd.drawFastHLine(344, 106, 128, GRID_DIM);
  labelCn(lcd, 344, 110, "当前目标", CYAN, PANEL_BG, uifont::FONT_SMALL);
  lcd.drawFastHLine(344, 152, 128, GRID_DIM);
  labelCn(lcd, 344, 158, "高度", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  labelCn(lcd, 378, 158, "ft", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  labelCn(lcd, 410, 158, "地速", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  labelCn(lcd, 444, 158, "kt", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  labelCn(lcd, 344, 204, "航向", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  labelCn(lcd, 378, 204, "deg", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  lcd.drawFastHLine(344, 240, 128, GRID_DIM);
  labelCn(lcd, 344, 244, "数据年龄", 0x8410, PANEL_BG, uifont::FONT_SMALL);
  lcd.setClipRect(0, 0, lcd.width(), lcd.height());
}

void drawFooterStatic() {
  lcd.fillRect(0, FOOTER_Y, SCREEN_W, FOOTER_H, PANEL);
  lcd.drawFastHLine(0, FOOTER_Y, SCREEN_W, 0x0182);
  for (int i = 0; i < 4; ++i) {
    const int x = i * TAB_W + (TAB_W - uifont::width(tabText[i], uifont::FONT_SMALL)) / 2;
    labelCn(lcd, x, FOOTER_Y + 5, tabText[i], page == tabs[i] ? AMBER : TEXT, PANEL);
  }
}

/* ---------------- 设置页内容 ---------------- */

int settingsMaxScroll() {
  const int content = SET_COUNT * SET_ROW_H;
  return content > SET_VIEW_H ? content - SET_VIEW_H : 0;
}

const char* settingName(int index) {
  switch (index) {
    case SET_AIRPORT: return "切换机场";
    case SET_GPS_FOLLOW: return "跟随 GPS 选机场";
    case SET_GPS_STATUS: return "GPS 定位";
    case SET_NEAREST: return "最近机场";
    case SET_RANGE: return "雷达量程";
    case SET_FILTER: return "目标过滤";
    case SET_TRAIL: return "航迹尾迹";
    case SET_LABEL: return "呼号标签";
    case SET_SWEEP: return "扫描线";
    case SET_INTERVAL: return "刷新间隔";
    case SET_BRIGHTNESS: return "屏幕亮度";
    case SET_NETWORK: return "网络";
    case SET_ABOUT: return "版本与内存";
    case SET_SOURCE: return "数据来源";
    case SET_BOOT: return "重启到固件引导页";
  }
  return "";
}

const char* settingValue(int index, char* buffer, size_t size) {
  switch (index) {
    case SET_AIRPORT:
      snprintf(buffer,size,"%s  >",stationLabel);
      break;
    case SET_GPS_FOLLOW:
      if (gpsSaveError) return gpsEnabled ? "开 / 保存失败" : "关 / 保存失败";
      return gpsEnabled ? "开" : "关";
    case SET_GPS_STATUS:
      if (position.state == gps::State::Unavailable) return "串口异常";
      if (position.state == gps::State::NoData) return "无信号";
      if (position.state == gps::State::Stale) return "信号过期";
      if (position.state == gps::State::NoFix) return "未定位";
      if (position.satellites<0) return "定位";
      snprintf(buffer,size,"定位 %d星",position.satellites);
      break;
    case SET_NEAREST:
      if (!position.nearest) return "--";
      snprintf(buffer,size,"%s  %.1f km",position.nearest->icao[0] ? position.nearest->icao : position.nearest->iata,
               (double)position.km);
      break;
    case SET_RANGE:
      snprintf(buffer, size, "%g NM", (double)RANGES_NM[rangeIndex]);
      break;
    case SET_FILTER:
      snprintf(buffer, size, "%s", g_filter == 0 ? "全部" : (g_filter == 1 ? "空中" : "有呼号"));
      break;
    case SET_TRAIL:
      snprintf(buffer, size, "%s", g_trail ? "开" : "关");
      break;
    case SET_LABEL:
      snprintf(buffer, size, "%s", g_callsignLabel ? "开" : "关");
      break;
    case SET_SWEEP:
      snprintf(buffer, size, "%s", g_sweep ? "开" : "关");
      break;
    case SET_INTERVAL:
      snprintf(buffer, size, "%u 秒", (unsigned)(INTERVALS_MS[g_intervalIndex] / 1000));
      break;
    case SET_BRIGHTNESS:
      snprintf(buffer, size, "%s", g_brightnessLevel == 0 ? "低" : (g_brightnessLevel == 1 ? "中" : "高"));
      break;
    case SET_NETWORK: {
      if (WiFi.status() != WL_CONNECTED) snprintf(buffer, size, "离线");
      else if (g_networkView == 0) {
        const String ssid = WiFi.SSID();
        truncateCallsign(buffer, size, ssid.c_str());
      } else snprintf(buffer, size, "%s", WiFi.localIP().toString().c_str());
      break;
    }
    case SET_BOOT:
      if (bootError[0]) return bootError;
      return bootArmed ? "再点一次确认（3秒）" : "点击进入  >";
    case SET_SOURCE:
      snprintf(buffer, size, "%s", "adsb.fi · adsbdb");
      break;
    case SET_ABOUT:
      /* 堆余量按 8 KB 分桶, 避免数值抖动导致每 2 秒重画一次 */
      snprintf(buffer, size, "V%s / 堆 %u KB", FW_VERSION,
               (unsigned)((ESP.getFreeHeap() / 1024 / 8) * 8));
      break;
  }
  return buffer;
}

void drawSettingsPage() {
  if (!g_settingsSpriteReady) { lcd.fillRect(0, HEADER_H, SCREEN_W, SCOPE_H, BG); labelCn(lcd, 48, 118, "PSRAM --"); return; }
  /*
   * 整页先在 PSRAM 精灵图里合成, 再一次性推到屏上。
   * 直接在屏上 fillRect + 逐行画字会把"擦除"和"写字"分成两次 SPI 传输,
   * 滚动时就会看到中间态 (拖尾、闪烁、底部残影)。合成后一次推屏就没有中间态。
   */
  /* 只清设置页自己的字段缓存, 避免整页反复重画 */
  for (int i = 0; i < SET_COUNT; ++i) {
    g_fieldCache[SET_SLOT0 + i][0] = '\0';
    g_fieldWidth[SET_SLOT0 + i] = 0;
  }
  g_settingsSprite.fillScreen(BG);
  char value[32];
  for (int i = 0; i < SET_COUNT; ++i) {
    const int screenY = SET_VIEW_TOP + i * SET_ROW_H - g_settingsScroll;
    const int y = screenY - HEADER_H;   /* 精灵图坐标 */
    if (y + SET_ROW_H <= 0 || y >= SCOPE_H) continue;
    const bool alert = i == SET_BOOT && (bootArmed || bootError[0]);
    const uint16_t red = 0xFB08;
    labelCn(g_settingsSprite, 16, y + 10, settingName(i), alert ? red : TEXT, BG, uifont::FONT_SMALL);
    putValueRight(g_settingsSprite, SET_SLOT0 + i, 456, y + 8, settingValue(i, value, sizeof(value)),
                  uifont::FONT_BODY, alert ? red : CYAN, BG);
    g_settingsSprite.drawFastHLine(12, y + SET_ROW_H - 8, 444, GRID_DIM);
  }
  /* 右侧滚动条 */
  const int maxScroll = settingsMaxScroll();
  if (maxScroll > 0) {
    const int trackH = SET_VIEW_H - 8;
    const int thumbH = trackH * SET_VIEW_H / (SET_COUNT * SET_ROW_H);
    const int thumbY = SET_VIEW_TOP + 4 + (trackH - thumbH) * g_settingsScroll / maxScroll;
    g_settingsSprite.fillRect(468, SET_VIEW_TOP + 4 - HEADER_H, 4, trackH, 0x0841);
    g_settingsSprite.fillRect(468, thumbY - HEADER_H, 4, thumbH, CYAN);
  }
  g_settingsSprite.pushSprite(0, HEADER_H);
  g_settingsRenderMs = millis();
}

/* 网络与内存状态每 2 秒检查一次, 只有真的变了才重画整页 (合成后推屏, 不会闪) */
void updateSettingsStatus() {
  char value[32];
  char about[40];
  char status[80];
  const char* network = settingValue(SET_NETWORK, value, sizeof(value));
  const char* memory = settingValue(SET_ABOUT, about, sizeof(about));
  snprintf(status, sizeof(status), "%s|%s", network, memory);
  if (strcmp(status, g_settingsStatusCache) != 0) {
    strncpy(g_settingsStatusCache, status, sizeof(g_settingsStatusCache) - 1);
    g_settingsStatusCache[sizeof(g_settingsStatusCache) - 1] = '\0';
    g_settingsDirty = true;
  }
}

void applyBrightness() {
  const uint8_t percent = BRIGHTNESS_PERCENT[g_brightnessLevel];
  lcd.setBrightness((uint8_t)(percent * 255 / 100));
  store::set_brightness(percent);
}

void cancelBoot(const char* reason) {
  if (!bootArmed && !bootError[0]) return;
  if (bootArmed) LOG_PRINTF("[FWMENU] cancel=%s\n",reason);
  bootArmed = false;
  bootError[0] = 0;
  g_settingsDirty = true;
}

int settingsRow(int y) {
  if (y < SET_VIEW_TOP || y >= SET_VIEW_TOP + SET_VIEW_H) return -1;
  return (y - SET_VIEW_TOP + g_settingsScroll) / SET_ROW_H;
}

void tapBoot() {
  // Never arm a hidden or partially rendered action during a scroll.
  if (!g_settingsSpriteReady || SET_VIEW_TOP + (SET_BOOT+1)*SET_ROW_H - g_settingsScroll > FOOTER_Y) return;
  const uint32_t now = millis();
  if (!bootArmed || now - bootTapMs >= BOOT_WINDOW_MS) {
    bootError[0] = 0;
    bootArmed = true;
    bootTapMs = now;
    LOG_PRINTLN("[FWMENU] armed window_ms=3000");
    return;
  }
  if (now - bootTapMs < 120) return; // ignore brief touch dropouts
  bootArmed = false;
  LOG_PRINTF("[FWMENU] confirmed elapsed_ms=%lu\n",(unsigned long)(now-bootTapMs));
  char msg[72]{};
  if (!fwmenu::switch_to_bootloader(msg,sizeof(msg))) {
    strlcpy(bootError,msg[0] ? msg : "切换失败, 请重试",sizeof(bootError));
    LOG_PRINTF("[FWMENU] failed: %s\n",bootError);
    return;
  }
  delay(160); // allow the non-blocking serial log task to flush
  ESP.restart();
}

void setFollow(bool enabled) {
  store::set_radar_setting("gps", enabled);
  gpsEnabled = store::radar_setting("gps", 0) != 0;
  gpsSaveError = gpsEnabled != enabled;
  follow = {};
  LOG_PRINTF("[GPS] follow=%d save_error=%d\n", gpsEnabled,gpsSaveError);
}

void cycleSetting(int index) {
  switch (index) {
    case SET_GPS_FOLLOW:
      setFollow(!gpsEnabled);
      break;
    case SET_GPS_STATUS:
    case SET_NEAREST:
      break;
    case SET_AIRPORT:
      editing = true;
      candidate = nullptr;
      entry[0] = 0;
      saveFailed = false;
      break;
    case SET_RANGE:
      rangeIndex = (uint8_t)((rangeIndex + 1) % (sizeof(RANGES_NM) / sizeof(RANGES_NM[0])));
      store::set_radar_setting("range", rangeIndex);
      g_scopeDirty = true;
      break;
    case SET_FILTER:
      g_filter = (uint8_t)((g_filter + 1) % 3);
      store::set_radar_setting("filter", g_filter);
      break;
    case SET_TRAIL:
      g_trail = !g_trail;
      store::set_radar_setting("trail", g_trail ? 1 : 0);
      break;
    case SET_LABEL:
      g_callsignLabel = !g_callsignLabel;
      store::set_radar_setting("label", g_callsignLabel ? 1 : 0);
      break;
    case SET_SWEEP:
      g_sweep = !g_sweep;
      store::set_radar_setting("sweep", g_sweep ? 1 : 0);
      break;
    case SET_INTERVAL:
      g_intervalIndex = (uint8_t)((g_intervalIndex + 1) % 3);
      store::set_radar_setting("interval", g_intervalIndex);
      radar_data::setPollInterval(INTERVALS_MS[g_intervalIndex]);
      break;
    case SET_BRIGHTNESS:
      g_brightnessLevel = (uint8_t)((g_brightnessLevel + 1) % 3);
      store::set_radar_setting("bright", g_brightnessLevel);
      applyBrightness();
      break;
    case SET_NETWORK:
      g_networkView = (uint8_t)((g_networkView + 1) % 2);
      break;
    case SET_BOOT:
      tapBoot();
      break;
    case SET_ABOUT:
    case SET_SOURCE:
      break;
  }
}

void drawStaticFrame() {
  /* 任何分支都要清掉这个标志, 否则主循环每轮都会重画整页 (设置页频闪的根因) */
  g_staticDirty = false;
  drawHeaderStatic();
  switch (page) {
    case Page::Scope: break;
    case Page::List:
    case Page::Details:
    case Page::Flights:
      resetFieldCaches();
      drawFooterStatic();
      return;
    case Page::Settings:
      /* 设置页整屏替换主体区, 不画雷达也不画右侧信息栏 */

      resetFieldCaches();
      g_settingsDirty = true;
      g_settingsRefreshMs = millis();
      drawFooterStatic();
      return;
  }
  drawInfoPanelStatic();
  drawFooterStatic();
  resetFieldCaches();
  g_scopeDirty = true;
}

/* 目标过滤: 0 全部 / 1 空中(有高度数据) / 2 有呼号 */
void applyFilter(radar_data::Snapshot& data) {
  if (g_filter == 0) return;
  size_t write = 0;
  for (size_t i = 0; i < data.count; ++i) {
    const auto& a = data.aircraft[i];
    const bool keep = (g_filter == 1) ? a.hasAltitude : (a.callsign[0] != 0);
    if (!keep) continue;
    if (write != i) data.aircraft[write] = data.aircraft[i];
    ++write;
  }
  data.count = write;
}

/* ---------------- 数据到界面 ---------------- */

int selectedIndex(const radar_data::Snapshot& data) {
  if (page != Page::Scope || !selectedHex[0]) return -1;
  for (size_t i = 0; i < data.count; ++i) {
    const auto& a = data.aircraft[i];
    if (strcmp(a.icao24, selectedHex)) continue;
    const auto p = projectTarget(a.latitude, a.longitude, station->lat, station->lon, RANGES_NM[rangeIndex]);
    const int dx = p.x-CX, dy = p.y-CY;
    if (dx*dx + dy*dy <= R*R) return (int)i;
    break;
  }
  selectedHex[0] = 0; // expired, filtered or out of range
  selectionDirty = true;
  return -1;
}

void updateInfoPanel(const radar_data::Snapshot& data, int chosen) {
  char value[26];
  char callsign[16];
  lcd.setClipRect(SCOPE_W, HEADER_H, SCREEN_W - SCOPE_W, SCOPE_H);

  snprintf(value, sizeof(value), "%u", (unsigned)data.count);
  putValueRight(lcd, F_COUNT, 472, 70, value, uifont::FONT_TITLE, data.count ? CYAN : TEXT);

  if (chosen >= 0) {
    const auto& a = data.aircraft[chosen];
    strlcpy(callsign, displayId(a), sizeof(callsign));
    if (uifont::width(callsign, uifont::FONT_BODY) > 128) {
      size_t n = strlen(callsign);
      while (n && uifont::width(callsign, uifont::FONT_BODY) > 108) callsign[--n] = 0;
      strlcat(callsign, "...", sizeof(callsign));
    }
    putValue(lcd, F_CALLSIGN, 344, 128, 128, callsign,
             uifont::FONT_BODY, CYAN);
    if (a.hasAltitude) {
      snprintf(value, sizeof(value), "%.0f", a.altitudeFt);
      putValue(lcd, F_ALT, 344, 178, 62, value, uifont::FONT_BODY);
    } else putValue(lcd, F_ALT, 344, 178, 62, "---", uifont::FONT_BODY);
    if (a.hasSpeed) {
      snprintf(value, sizeof(value), "%.0f", a.groundSpeedKt);
      putValue(lcd, F_SPD, 410, 178, 62, value, uifont::FONT_BODY);
    } else putValue(lcd, F_SPD, 410, 178, 62, "---", uifont::FONT_BODY);
    if (a.hasTrack) {
      snprintf(value, sizeof(value), "%03.0f", a.trackDeg);
      putValue(lcd, F_HDG, 344, 222, 62, value, uifont::FONT_BODY);
    } else putValue(lcd, F_HDG, 344, 222, 62, "---", uifont::FONT_BODY);
    snprintf(value, sizeof(value), "%.0f s", a.positionAgeSec);
    putValueRight(lcd, F_AGE, 472, 242, value, uifont::FONT_BODY,
             a.positionAgeSec > 60.0f ? AMBER : CYAN);
  } else {
    putValue(lcd, F_CALLSIGN, 344, 128, 128, drawnCount ? "点击飞机" : "暂无目标", uifont::FONT_BODY, 0x8410);
    putValue(lcd, F_ALT, 344, 178, 62, "---", uifont::FONT_BODY);
    putValue(lcd, F_SPD, 410, 178, 62, "---", uifont::FONT_BODY);
    putValue(lcd, F_HDG, 344, 222, 62, "---", uifont::FONT_BODY);
    putValueRight(lcd, F_AGE, 472, 242, "无数据", uifont::FONT_BODY, 0x8410);
  }

  const bool connected = WiFi.status() == WL_CONNECTED;
  const bool failed = data.lastError[0] != 0;
  const char* state = !connected ? "网络离线" : !failed ? "网络已连接" :
                      data.count ? "更新失败, 缓存" : "更新失败, 重试";
  putValue(lcd, F_NET, 344, 264, 128, state, uifont::FONT_SMALL,
           !connected ? 0xF800 : failed ? AMBER : 0x07E0);
  lcd.setClipRect(0, 0, lcd.width(), lcd.height());
}

void updateHeaderValues() {
  const bool connected = WiFi.status() == WL_CONNECTED;
  putValue(lcd, F_WIFI, 352, 6, 60, connected ? "联网" : "离线", uifont::FONT_SMALL,
           connected ? 0x07E0 : 0xF800, PANEL);
  if (page != Page::Scope && page != Page::Settings) return;
  char range[16];
  snprintf(range, sizeof(range), "%02.0fNM", (double)RANGES_NM[rangeIndex]);
  putValue(lcd, F_RANGE, 425, 7, 46, range, uifont::FONT_SMALL, AMBER, PANEL);
}

constexpr int ROWS = 5, ROW_TOP = 96, ROW_H = 38;
struct BoardRow {
  char hex[8], call[12], reg[16], altitude[12], speed[12];
  route_lookup::Route route;
};
struct Board {
  BoardRow row[ROWS];
  int arrivals, departures, pending, offset, count;
  bool inbound;
  char time[10];
};
Board visible{};
bool inbound = false, bodyDirty = true;
int listOffset = 0, flightOffset = 0;
Page detailSource = Page::List;
char detailHex[8]{};
bool showCredit = false;
uint32_t lastBodyMs = 0;

void updateTime(char* out, size_t cap, uint64_t epoch) {
  if (epoch >= 1000000000000ULL) epoch /= 1000;
  if (epoch < 1577836800ULL || epoch >= 4102444800ULL) { strlcpy(out, "--", cap); return; }
  const unsigned t = (unsigned)((epoch + 8 * 3600) % 86400);
  snprintf(out, cap, "%02u:%02u:%02u", t / 3600, t / 60 % 60, t % 60);
}
const char* field(const char* text) { return text[0] ? text : "--"; }
void cell(LovyanGFX& g, int x, int y, int w, const char* text, uint16_t color,
          bool right = false, uint8_t size = 20) {
  if (size > 16 && uifont::width(text, size) > w) size = 16;
  char clipped[64];
  if (uifont::width(text, size) > w) {
    strlcpy(clipped, text, sizeof(clipped));
    size_t n = strlen(clipped);
    while (n && uifont::width(clipped, size) + uifont::width("...", size) > w) {
      do { --n; } while (n && (clipped[n] & 0xc0) == 0x80);
      clipped[n] = 0;
    }
    strlcat(clipped, "...", sizeof(clipped));
    text = clipped;
  }
  const int left = right ? x + w - uifont::width(text, size) : x;
  g.setClipRect(x, y, w, 26);
  labelCn(g, left, y + (20 - size) / 2, text, color, BG, size);
  g.setClipRect(0, 0, g.width(), g.height());
}
LovyanGFX& bodyCanvas() {
  return g_settingsSpriteReady ? static_cast<LovyanGFX&>(g_settingsSprite) : lcd;
}
void submitBody() {
  if (g_settingsSpriteReady) g_settingsSprite.pushSprite(0, HEADER_H);
  bodyDirty = false;
}
void drawBoard(const radar_data::Snapshot& data) {
  if (!bodyDirty && (touch.down || millis() - lastBodyMs < 350)) return;
  lastBodyMs = millis();
  const bool airport = page == Page::Flights;
  int& offset = airport ? flightOffset : listOffset;
  Board next{};
  next.inbound = inbound;
  updateTime(next.time, sizeof(next.time), data.serverNow);
  uint8_t ids[radar_data::MAX_AIRCRAFT];
  route_lookup::Route routes[radar_data::MAX_AIRCRAFT];
  for (size_t i = 0; i < data.count; ++i) {
    const auto route = route_lookup::lookup(data.aircraft[i].callsign);
    if (route.dest[0] == '.') ++next.pending;
    if (airport) {
      const bool arr = !strcmp(route.dest, station->iata), dep = !strcmp(route.origin, station->iata);
      if (arr == dep) continue;
      if (arr) ++next.arrivals;
      else ++next.departures;
      if (arr != inbound) continue;
    }
    ids[next.count] = i;
    routes[next.count++] = route;
  }
  if (offset >= next.count) offset = next.count ? (next.count - 1) / ROWS * ROWS : 0;
  next.offset = offset;
  for (int i = 0; i < ROWS && i + offset < next.count; ++i) {
    const auto& a = data.aircraft[ids[i + offset]];
    auto& r = next.row[i];
    strlcpy(r.hex, a.icao24, sizeof(r.hex));
    strlcpy(r.call, a.callsign, sizeof(r.call));
    strlcpy(r.reg, a.registration, sizeof(r.reg));
    r.route = routes[i + offset];
    if (a.hasAltitude) snprintf(r.altitude, sizeof(r.altitude), "%.0f", a.altitudeFt);
    if (a.hasSpeed) snprintf(r.speed, sizeof(r.speed), "%.0f", a.groundSpeedKt);
  }
  if (!bodyDirty && !memcmp(&visible, &next, sizeof(next))) return;
  visible = next;
  LovyanGFX& g = bodyCanvas();
  const int t = g_settingsSpriteReady ? 0 : HEADER_H;
  g.fillRect(0, t, SCREEN_W, SCOPE_H, BG);
  char buf[48];
  if (airport) {
    for (int i = 0; i < 2; ++i) {
      const bool active = inbound == (i == 1);
      g.fillRoundRect(5 + i * 102, t + 2, 98, 36, 4, active ? GRID_DIM : PANEL);
      snprintf(buf, sizeof(buf), "%s %d", i ? "进港" : "出港", i ? next.arrivals : next.departures);
      cell(g, 16 + 102*i, t + 6, 80, buf, active ? AMBER : TEXT);
    }
    snprintf(buf, sizeof(buf), "查询 %d", next.pending);
    cell(g, 214, t+7, 76, buf, TEXT, false, 16);
  } else {
    snprintf(buf, sizeof(buf), "空域目标  %d", next.count);
    cell(g, 10, t+6, 148, buf, CYAN);
    cell(g, 166, t+7, 120, "ft  /  kt  ·  UTC+8", TEXT, false, 16);
  }
  const int pages = next.count ? (next.count + ROWS - 1) / ROWS : 1;
  snprintf(buf, sizeof(buf), "%d / %d", offset / ROWS + 1, pages);
  g.fillRoundRect(298, t+2, 50, 36, 4, PANEL);
  g.fillRoundRect(422, t+2, 50, 36, 4, PANEL);
  cell(g, 316, t+6, 24, "<", offset ? CYAN : TEXT);
  cell(g, 353, t+6, 65, buf, TEXT);
  cell(g, 440, t+6, 24, ">", offset + ROWS < next.count ? CYAN : TEXT);
  const int x[] = {8, 112, 202, 265, 334, 392};
  const int w[] = {99, 85, 57, 62, 50, 78};
  const char* headers[] = {"呼号", airport ? "出发" : "机号", airport ? "到达" : "目的地", "高度", "速度", "更新"};
  for (int j = 0; j < 6; ++j) cell(g, x[j], t+41, w[j], headers[j], 0x8DB5, j>=3, 16);
  if (!next.count) cell(g, 110, t+124, 300, airport ? (*station->iata ? "空域内暂无匹配航线" : "无 IATA 代码, 无法匹配航线") : "当前无有效目标", TEXT);
  for (int i = 0; i < ROWS && i + offset < next.count; ++i) {
    const auto& r = next.row[i];
    const int y = t + ROW_TOP - HEADER_H + i * ROW_H;
    if (i & 1) g.fillRect(0, y, SCREEN_W, ROW_H, PANEL);
    g.drawFastHLine(6, y, 468, GRID_DIM);
    const char* values[] = {field(r.call), airport ? r.route.origin : field(r.reg), r.route.dest,
                            field(r.altitude), field(r.speed), next.time};
    for (int j = 0; j < 6; ++j) {
      const uint16_t color = !j ? CYAN : (j == 2 || (airport && j == 1)) ? AMBER : TEXT;
      cell(g, x[j], y + 6, w[j], values[j], color, j >= 3, j == 5 ? 16 : 20);
    }
  }
  submitBody();
  LOG_PRINTF("[BOARD] page=%u offset=%d rows=%d arr=%d dep=%d snapshot=%s\n",
             (unsigned)page, offset, next.count, next.arrivals, next.departures, next.time);
}

void drawDetails(const radar_data::Snapshot& data) {
  if (!bodyDirty && millis() - lastBodyMs < 300) return;
  lastBodyMs = millis();
  const radar_data::Aircraft* target = nullptr;
  for (size_t i = 0; i < data.count; ++i) {
    if (detailHex[0] && !strcmp(data.aircraft[i].icao24, detailHex)) { target = &data.aircraft[i]; break; }
  }
  const auto route = target ? route_lookup::lookup(target->callsign) : route_lookup::Route{};
  const auto photo = aircraft_photo::status(target ? target->registration : "");
  static char previous[96]{};
  char key[96];
  snprintf(key, sizeof(key), "%lu-%d-%s-%s-%lu-%d", (unsigned long)data.successCount, !!target,
           route.origin, route.dest, (unsigned long)photo.pageId, photo.pending);
  if (!bodyDirty && !strcmp(previous, key)) return;
  strlcpy(previous, key, sizeof(previous));
  auto& g = bodyCanvas();
  const int t = g_settingsSpriteReady ? 0 : HEADER_H;
  g.fillRect(0, t, SCREEN_W, SCOPE_H, BG);
  g.fillRoundRect(5, t+2, 82, 36, 5, GRID_DIM);
  cell(g, 12, t+5, 72, "< 返回", CYAN);
  if (!target) {
    cell(g, 98, t+115, 330, "目标已离开当前空域", TEXT);
    submitBody();
    return;
  }
  const auto& a = *target;
  cell(g, 94, t+6, 123, field(a.callsign), AMBER);
  char v[48], tm[10];
  updateTime(tm, sizeof(tm), data.serverNow);
  putValue(lcd, 39, 206, 4, 123, tm, uifont::FONT_SMALL, TEXT, PANEL);
  auto line = [&](int i, const char* title, const char* value) {
    cell(g, 8, t+40+i*24, 63, title, 0x8DB5, false, 16);
    cell(g, 74, t+40+i*24, 142, value, TEXT, true);
  };
  line(0, "ICAO24", field(a.icao24));
  line(1, "机号", field(a.registration));
  snprintf(v, sizeof(v), "%s / %s", field(a.type), field(a.category));
  line(2, "机型/类", v);
  line(3, "机种", className(classify(a.type,a.category)));
  if (a.hasAltitude) snprintf(v, sizeof(v), "%.0f ft", a.altitudeFt);
  line(4, "高度", a.hasAltitude ? v : "--");
  if (a.hasSpeed) snprintf(v, sizeof(v), "%.0f kt", a.groundSpeedKt);
  line(5, "地速", a.hasSpeed ? v : "--");
  if (a.hasTrack) snprintf(v, sizeof(v), "%03.0f°", a.trackDeg);
  line(6, "航迹角", a.hasTrack ? v : "--");
  snprintf(v, sizeof(v), "%s → %s", route.origin, route.dest);
  line(7, "航线", v);
  line(8, "机龄", "未知");
  g.drawFastVLine(220, t+3, 253, GRID_DIM);
  if (showCredit && photo.pageId) {
    cell(g, 227, t+8, 248, "Wikimedia Commons", CYAN);
    cell(g, 227, t+39, 248, photo.artist, TEXT, false, 16);
    cell(g, 227, t+65, 248, "https://commons.wikimedia.org/", TEXT, false, 16);
    snprintf(v, sizeof(v), "?curid=%lu", (unsigned long)photo.pageId);
    cell(g, 227, t+86, 248, v, TEXT, false, 16);
    cell(g, 227, t+113, 248, photo.license, CYAN);
    cell(g, 227, t+143, 248, "https://creativecommons.org/", TEXT, false, 16);
    cell(g, 227, t+164, 248, strstr(photo.license, "SA") ? "licenses/by-sa/4.0/" : "licenses/by/4.0/", TEXT, false, 16);
    cell(g, 227, t+196, 248, "< 照片", AMBER, false, 16);
  } else if (aircraft_photo::paint(g, a.registration, photo.pageId, 226, t)) {
    cell(g, 227, t+185, 248, photo.artist, TEXT, false, 16);
    snprintf(v, sizeof(v), "WM #%lu  %s", (unsigned long)photo.pageId, photo.license);
    cell(g, 227, t+205, 248, v, TEXT, false, 16);
  } else {
    g.fillRoundRect(230, t+8, 240, 175, 6, PANEL);
    g.drawCircle(350, t+74, 30, GRID);
    drawSymbol(g, 350, t+74, 45.0f, symbolStyle(a.type, a.category), CYAN);
    cell(g, 310, t+118, 150, photo.pending ? "照片查询中" : "暂无照片", TEXT, false, 16);
  }
  cell(g, 227, t+230, 248, a.description[0] ? a.description : field(a.type), CYAN, false, 16);
  submitBody();
  LOG_PRINTF("[DETAIL] hex=%s reg=%s time=%s photo=%lu\n", detailHex, field(a.registration), tm, (unsigned long)photo.pageId);
}

void switchPage(Page next) {
  cancelBoot("page");
  editing = false;
  if (page == Page::Details) aircraft_photo::cancel();
  showCredit = false;
  if (next == Page::Flights && page != Page::Details) {
    inbound = false;
    flightOffset = 0;
  }
  if (next == Page::List && page != Page::Details) listOffset = 0;
  lastBodyMs = 0;
  bodyDirty = true;
  touch = {};
  lastScopeUp = 0;
  g_settingsScroll = 0;
  g_settingsRenderMs = g_settingsRefreshMs = 0;
  g_settingsDirty = next == Page::Settings;
  g_settingsStatusCache[0] = 0;
  if (page != next) {
    page = next;
    g_staticDirty = true;
    lastFrame = millis() - FRAME_MS;
  }
}

// Keyboard coordinates are relative to the 480 x 262 body sprite.
constexpr const char* keyRows[] = {"QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM"};
constexpr int keyTop = 70, keyPitch = 46, keyHeight = 46;
int keyLeft(int row) { return (SCREEN_W - (int)strlen(keyRows[row])*keyPitch)/2; }
void drawAirportEditor() {
  if (!g_settingsSpriteReady) return;
  auto& g = g_settingsSprite;
  g.fillScreen(BG);
  labelCn(g,12,8,"切换机场",CYAN,BG,20);
  labelCn(g,112,10,stationLabel,TEXT,BG,16);
  g.fillRoundRect(312,3,156,38,5,PANEL);
  labelCn(g,328,5,*entry ? entry : "_ _ _ _",AMBER,PANEL,28);
  char line[80];
  if (candidate) {
    snprintf(line,sizeof(line),"%s%s%s   %s",candidate->iata,
             *candidate->iata && *candidate->icao ? " / " : "",candidate->icao,candidate->name);
  }
  const char* hint = saveFailed ? "保存失败" : candidate ? line :
      strlen(entry) < 3 ? "请输入 IATA 三字码或 ICAO 四字码" :
      strlen(entry)==3 ? "未找到三字码, 可输入第四位" : "未找到机场";
  cell(g,12,42,454,hint,candidate && !saveFailed ? 0x07E0 : TEXT,false,16);
  auto button = [&](int x,int y,int w,const char* label,uint16_t fg,uint16_t bg) {
    g.fillRoundRect(x+2,y+2,w-4,42,5,bg);
    g.drawRoundRect(x+2,y+2,w-4,42,5,GRID_DIM);
    labelCn(g,x+(w-uifont::width(label,20))/2,y+10,label,fg,bg,20);
  };
  for (int r=0;r<3;++r) {
    for (int i=0;keyRows[r][i];++i) {
      char ch[2] = {keyRows[r][i],0};
      button(keyLeft(r)+i*keyPitch,keyTop+r*keyHeight,keyPitch,ch,SELECTED,PANEL);
    }
  }
  button(0,212,120,"取消",TEXT,PANEL);
  button(120,212,120,"清空",TEXT,PANEL);
  button(240,212,120,"删除",AMBER,PANEL);
  button(360,212,120,"确认",candidate ? SELECTED : 0x630C,candidate ? GRID : PANEL);
  g.pushSprite(0,HEADER_H);
}

bool changeStation(const Airport* next) {
  if (next == station) return true;
  if (!airportCheck && !store::set_radar_airport(next->code())) return false;
  setStation(next);
  memset(&g_view,0,sizeof(g_view));
  selectedHex[0] = detailHex[0] = 0;
  drawnCount = 0;
  visible = {};
  flightOffset = listOffset = 0;
  selectionDirty = g_scopeDirty = g_staticDirty = bodyDirty = true;
  return true;
}

void updateGps() {
  const auto r = gps::read();
  if (page==Page::Settings && !editing && (position.state!=r.state || position.satellites!=r.satellites ||
      position.nearest!=r.nearest || lroundf(position.km*10)!=lroundf(r.km*10))) g_settingsDirty=true;
  position=r;
  if (!gpsEnabled || editing || airportCheck || bootArmed || touch.down || waitRelease || page==Page::Details) return;
  if (!follow.ready(r,station)) return;
  gpsSaveError = !changeStation(r.nearest);
  if (gpsSaveError) follow = {false}; // don't retry a failed write on every frame
  g_settingsDirty=true;
  LOG_PRINTF("[GPS] center=%s save_error=%d\n",station->code(),gpsSaveError);
}

void airportKey(int x,int y) {
  size_t n = strlen(entry);
  if (y >= keyTop && y < keyTop+3*keyHeight) {
    const int r = (y-keyTop)/keyHeight;
    const int left = keyLeft(r);
    if (x < left || n >= 4) return;
    const size_t k = (x-left)/keyPitch;
    if (k >= strlen(keyRows[r])) return;
    entry[n] = keyRows[r][k];
    entry[n+1] = 0;
  } else if (y >= 212 && y < 258) {
    if (x < 120) { switchPage(Page::Settings); return; }
    if (x < 240) entry[0] = 0;
    else if (x < 360) { if (n) entry[n-1] = 0; }
    else {
      if (!candidate) return;
      if (!airportCheck && gpsEnabled) setFollow(false);
      if ((!airportCheck && gpsEnabled) || !changeStation(candidate)) {
        saveFailed = g_settingsDirty = true;
        return;
      }
      switchPage(Page::Scope);
      return;
    }
  } else return;
  saveFailed = false;
  candidate = airport_db::find(entry);
  g_settingsDirty = true;
}

void handleTap(int x, int y) {
  if (page == Page::Settings) {
    if (editing) { airportKey(x,y-HEADER_H); return; }
    if (g_settingsSpriteReady) {
      const int index = settingsRow(y);
      if (index >= 0 && index < SET_COUNT) {
        cycleSetting(index);
        g_settingsDirty = true;
      }
    }
    return;
  }
  if (page == Page::Scope && y < HEADER_H && x >= 418) {
    rangeIndex = (uint8_t)((rangeIndex + 1) % (sizeof(RANGES_NM) / sizeof(RANGES_NM[0])));
    g_scopeDirty = true;
    return;
  }
  if (page == Page::Details) {
    if (y >= HEADER_H && y < HEADER_H + 40 && x < 92) switchPage(detailSource);
    else if (x >= 226 && y >= HEADER_H) { showCredit = !showCredit; bodyDirty = true; }
    return;
  }
  if ((page == Page::Flights || page == Page::List) && y >= HEADER_H) {
    int& offset = page == Page::List ? listOffset : flightOffset;
    if (y < HEADER_H + 40) {
      if (page == Page::Flights && x < 208) {
        inbound = x >= 106;
        flightOffset = 0;
      } else if (x >= 290 && x < 352 && offset >= ROWS) offset -= ROWS;
      else if (x >= 418 && offset + ROWS < visible.count) offset += ROWS;
      else return;
      bodyDirty = true;
    } else if (y >= ROW_TOP && y < ROW_TOP + ROWS * ROW_H) {
      const auto& r = visible.row[(y - ROW_TOP) / ROW_H];
      if (!r.hex[0]) return;
      strlcpy(detailHex, r.hex, sizeof(detailHex));
      strlcpy(selectedHex, r.hex, sizeof(selectedHex));
      detailSource = page;
      switchPage(Page::Details);
      aircraft_photo::request(r.reg);
    }
  }
}

// getTouch already reports landscape coordinates. Only a new press owns the footer.
void onTouch(bool down, int x, int y, bool replay = false) {
  if (waitRelease) {
    if (!down) waitRelease = false;
    return;
  }
  if (down && (x < 0 || y < 0 || x >= SCREEN_W || y >= SCREEN_H)) {
    if (touch.scope) touch.dragging = true;
    return;
  }
  if (down && !touch.down) {
    if (y >= FOOTER_Y) {
      const Page previous = page;
      switchPage(tabs[x / TAB_W]);
      waitRelease = true; // do not send the same finger to the new page
      if (!replay) LOG_PRINTF("[NAV] touch x=%d y=%d from=%u to=%u\n", x, y,
                              (unsigned)previous, (unsigned)page);
      return;
    }
    if (page == Page::Settings && settingsRow(y) != SET_BOOT) cancelBoot("elsewhere");
    touch.down = true;
    touch.x = x;
    touch.y = touch.lastY = y;
    if (page == Page::Scope && x < SCOPE_W && y >= HEADER_H) {
      touch.scope = true;
      touch.replaying = replay;
      touch.started = millis();
      touch.dragging = lastScopeUp && touch.started - lastScopeUp < 90;
      const int hit = nearest(drawn, drawnCount, x, y);
      if (hit >= 0) strlcpy(touch.candidate, drawn[hit].hex, sizeof(touch.candidate));
    }
    touch.scrollable = page == Page::Settings && !editing && y >= HEADER_H && y < FOOTER_Y;
    return;
  }
  if (!touch.down) return;
  if (down) {
    if (touch.scope) {
      const int dx = x-touch.x, dy = y-touch.y;
      if (x >= SCOPE_W || y < HEADER_H || y >= FOOTER_Y || dx*dx + dy*dy > 100) touch.dragging = true;
      if (millis() - touch.started >= 15) touch.stable = true;
      return;
    }
    if (abs(y - touch.y) > 18 || abs(x - touch.x) > 18 || y >= FOOTER_Y) touch.dragging = true;
    if (touch.scrollable && settingsRow(touch.y) == SET_BOOT && settingsRow(y) != SET_BOOT)
      touch.dragging = true;
    if (touch.dragging && touch.scrollable) {
      cancelBoot("drag");
      const int next = constrain(g_settingsScroll + touch.lastY - y, 0, settingsMaxScroll());
      if (next != g_settingsScroll) g_settingsDirty = true;
      g_settingsScroll = next;
      touch.lastY = y;
    }
    return;
  }
  const Gesture ended = touch;
  touch = {};
  if (ended.scope) {
    lastScopeUp = millis();
    if (page != Page::Scope || ended.dragging || !ended.stable || lastScopeUp-ended.started > 600) return;
    strlcpy(selectedHex, ended.candidate, sizeof(selectedHex));
    selectionDirty = true;
    LOG_PRINTF("[PICK] %s x=%d y=%d range=%g hex=%s\n", replay ? "replay" : "touch",
               ended.x, ended.y, (double)RANGES_NM[rangeIndex], selectedHex[0] ? selectedHex : "--");
    return;
  }
  if (!ended.dragging) handleTap(ended.x, ended.y);
  else if (ended.scrollable) {
    const int row = (g_settingsScroll + SET_ROW_H / 2) / SET_ROW_H;
    g_settingsScroll = constrain(row * SET_ROW_H, 0, settingsMaxScroll());
    g_settingsDirty = true;
  }
}

void replayScrollToEnd() {
  for (int i=0; i<2 && g_settingsScroll<settingsMaxScroll(); ++i) {
    onTouch(true,100,FOOTER_Y-6,true);
    onTouch(true,100,SET_VIEW_TOP,true);
    onTouch(false,0,0,true);
  }
}

// Exercise the real dispatcher before drawing. No touch hardware, display or NVS writes.
bool checkNavigation() {
  bool ok = true;
  for (int i = 0; i < 4; ++i) {
    for (int edge : {0, TAB_W - 1}) {
      switchPage(Page::Settings);
      replayScrollToEnd();
      ok &= g_settingsScroll == settingsMaxScroll();
      onTouch(true, i * TAB_W + edge, edge ? SCREEN_H - 1 : FOOTER_Y, true);
      ok &= page == tabs[i] && !touch.down && !touch.dragging && !g_settingsScroll;
      onTouch(true, 420, 100, true);
      onTouch(false, 0, 0, true);
      ok &= page == tabs[i] && !waitRelease;
    }
  }
  switchPage(Page::Settings);
  onTouch(true, 60, 180, true);
  onTouch(true, 60, 310, true);
  onTouch(false, 0, 0, true);
  ok &= page == Page::Settings;
  switchPage(Page::Scope);
  return ok;
}
// Optional local USB display check. A physical touch cancels the replay.
void boardCheck(bool pressed) {
  static uint8_t stage = 0, matched = 0, pickMatched = 0, scopeMatched = 0;
  static Hit sample{};
  static uint8_t originalRange;
  static bool pickMode = false;
  static uint32_t due = 0;
  static int offset = 0, testRow = 0;
  scopeCheck.pump();
  if (pressed) scopeCheck.stop();
  if (pressed && stage != 255) {
    if (stage >= 50 && stage <= 57) {
      cancelBoot("replay-interrupted");
      touch = {};
      waitRelease = true;
    }
    if (airportCheck) {
      airportCheck = false;
      if (strcmp(station->code(),"SJW")) {
        setStation(airport_db::find("SJW"));
        memset(&g_view,0,sizeof(g_view));
        drawnCount = 0;
        g_staticDirty = g_scopeDirty = true;
      }
      switchPage(Page::Scope);
      waitRelease = true;
    }
    if (pickMode && stage >= 11) {
      touch = {};
      waitRelease = true;
      rangeIndex = originalRange;
      selectedHex[0] = 0;
      g_scopeDirty = true;
    }
    stage = 255;
  }
  if (stage == 255) return;
  if (!stage) {
    if (millis() > 60000) { stage = 255; return; }
    constexpr char cmd[] = "FIDS-CHECK\n";
    while (Serial.available()) {
      const int ch = Serial.read();
      // Explicit local diagnostic. The last two taps reboot into app1.
      constexpr char bootCmd[] = "FWMENU-CHECK\n";
      static size_t bootPos = 0;
      bootPos = ch == bootCmd[bootPos] ? bootPos+1 : 0;
      if (bootPos == sizeof(bootCmd)-1) { stage = 50; break; }
      constexpr char photoCmd[] = "PHOTO-CHECK\n";
      static size_t photoPos = 0;
      photoPos = ch == photoCmd[photoPos] ? photoPos+1 : 0;
      if (photoPos==sizeof(photoCmd)-1) {
        photoPos=0;
        LOG_PRINTLN("[PHOTO] USB sample B-3167, no radar injection");
        aircraft_photo::request("B-3167");
        stage=255;
        return;
      }
      constexpr char aptCmd[] = "AIRPORT-CHECK\n";
      static size_t aptPos = 0;
      aptPos = ch == aptCmd[aptPos] ? aptPos+1 : 0;
      if (aptPos == sizeof(aptCmd)-1) {
        aptPos = 0;
        if (!strcmp(station->code(),"SJW")) { airportCheck = true; stage = 40; break; }
      }
      constexpr char scopeCmd[] = "SCOPE-CHECK\n";
      if (ch == scopeCmd[scopeMatched]) ++scopeMatched; else scopeMatched = 0;
      if (scopeMatched == sizeof(scopeCmd)-1) { stage = 30; break; }
      constexpr char pickCmd[] = "PICK-CHECK\n";
      if (ch == pickCmd[pickMatched]) ++pickMatched; else pickMatched = 0;
      if (pickMatched == sizeof(pickCmd)-1) {
        pickMode = true;
        originalRange = rangeIndex;
        stage = 10;
        break;
      }
      if (ch == cmd[matched]) ++matched; else matched = 0;
      if (matched == sizeof(cmd)-1) { stage = 1; break; }
    }
    return;
  }
  if (stage == 30) {
    if (!drawnCount && millis() < 40000) return;
    scopeCheck.savedSweep = g_sweep;
    g_sweep = false;
    scopeCheck.active = true;
    stage = 255;
    return;
  }
  if ((int32_t)(millis() - due) < 0) return;
  auto tap = [](int x, int y) { onTouch(true,x,y,true); onTouch(false,0,0,true); };
  if (stage >= 50 && stage <= 57) {
    const int y = SET_VIEW_TOP + SET_VIEW_H - SET_ROW_H/2;
    bool ok = true;
    switch (stage) {
      case 50: tap(420,305); ok = page == Page::Settings; break;
      case 51:
        replayScrollToEnd();
        ok = g_settingsScroll == settingsMaxScroll() && settingsRow(y) == SET_BOOT;
        break;
      case 52: tap(200,y); ok = bootArmed; break;
      case 53: ok = !bootArmed; break;
      case 54: tap(200,y); ok = bootArmed; break;
      case 55: tap(200,y-SET_ROW_H); ok = !bootArmed; break;
      case 56: tap(200,y); ok = bootArmed; break;
      case 57: if (bootArmed) tap(200,y); ok = false; break; // success restarts
    }
    LOG_PRINTF("[FWMENU] replay step=%u scroll=%d ok=%d\n",stage,g_settingsScroll,ok);
    due = millis() + (stage==52 ? 3300 : 450);
    stage = ok ? stage+1 : 255;
    return;
  }
  if (airportCheck) {
    // Explicit USB replay only. Exercise the same keys without writing NVS.
    static uint32_t deadline;
    const auto key = [&](char c) {
      for (int i=0;i<3;++i) {
        const char* k = strchr(keyRows[i],c);
        if (k) tap(keyLeft(i)+(k-keyRows[i])*keyPitch+23, HEADER_H+keyTop+i*keyHeight+23);
      }
    };
    if (stage==40) {
      tap(420,305); tap(100,50);
      key('X'); key('X'); key('X'); key('X'); tap(420,264);
      LOG_PRINTF("[APT-TEST] invalid=%d\n", editing && !candidate && !strcmp(entry,"XXXX"));
      tap(180,264); key('P'); key('E'); key('X'); tap(300,264); key('K');
      LOG_PRINTF("[APT-TEST] editor=%d preview=%s\n",editing,candidate ? candidate->icao : "--");
    } else if (stage==41 || stage==43) {
      tap(420,264);
      LOG_PRINTF("[APT-TEST] applied=%s empty=%d radar=%d\n",stationLabel,!g_view.count,page==Page::Scope);
      deadline = millis()+30000;
    } else {
      if (!g_view.receivedAtMs && (int32_t)(millis()-deadline)<0) return;
      LOG_PRINTF("[APT-TEST] center=%s status=%d targets=%u visible=%u\n",stationLabel,g_view.httpStatus,(unsigned)g_view.count,(unsigned)drawnCount);
      if (stage==44) { airportCheck = false; stage=255; return; }
      tap(420,305); tap(100,50); key('Z'); key('B'); key('S'); key('J');
    }
    ++stage;
    due = millis()+1500;
    return;
  }
  if (pickMode) {
    // Only run on explicit USB request. Replay against live rendered symbols.
    if (stage == 10 || stage == 14) {
      if (!drawnCount) {
        if (millis() < 45000) return;
        LOG_PRINTLN("[PICK] replay skipped: no visible aircraft");
        stage = 16;
      } else {
        sample = drawn[drawnCount-1];
        onTouch(true, sample.x, sample.y, true);
      }
    } else if (stage == 11 || stage == 15) {
      onTouch(true, sample.x+1, sample.y, true);
      onTouch(false,0,0,true);
      LOG_PRINTF("[PICK] replay match=%d range=%g\n", !strcmp(sample.hex,selectedHex), (double)RANGES_NM[rangeIndex]);
    } else if (stage == 12) {
      onTouch(true,10,100,true);
      touch.started -= 25;
      onTouch(true,40,100,true);
      onTouch(false,0,0,true);
      LOG_PRINTF("[PICK] drag_ignored=%d\n", !strcmp(sample.hex,selectedHex));
    } else if (stage == 13) {
      rangeIndex = originalRange == 3 ? 2 : 3;
      g_scopeDirty = true;
    }
    if (stage == 16) onTouch(true, 8, 50, true);
    if (stage == 17) {
      onTouch(true, 8, 50, true);
      onTouch(false,0,0,true);
      rangeIndex = originalRange;
      g_scopeDirty = true;
    }
    if (stage == 18) {
      LOG_PRINTF("[PICK] clear=%d restored=%g\n", !selectedHex[0], (double)RANGES_NM[rangeIndex]);
      stage = 255;
      return;
    }
    ++stage;
    due = millis() + (touch.down ? 50 : 450);
    return;
  }
  if (stage == 1) {
    if (!g_view.count && millis() < 50000) return;
    tap(180,305);
  } else if (stage == 2) {
    if (visible.count > ROWS) tap(450,46);
  } else if (stage == 3) {
    offset = listOffset;
    while (testRow < ROWS && !visible.row[testRow].reg[0]) ++testRow;
    if (testRow < ROWS) tap(38, ROW_TOP + ROW_H*testRow + 15);
  } else if (stage == 4) {
    if (page == Page::Details && testRow < ROWS && aircraft_photo::status(visible.row[testRow].reg).pending) return;
    LOG_PRINTF("[CHECK] details=%d\n", page == Page::Details);
    tap(36,46);
  } else if (stage == 5) {
    LOG_PRINTF("[CHECK] list_return=%d offset=%d\n", page == Page::List && offset == listOffset, listOffset);
    tap(300,305);
  } else if (stage == 6) {
    tap(135,46);
  } else {
    LOG_PRINTF("[CHECK] inbound=%d\n", page == Page::Flights && inbound);
    tap(60,305);
    stage = 255;
    return;
  }
  ++stage;
  due = millis() + 1400;
}
} // namespace

MapPoint projectTarget(float lat, float lon, float centerLat, float centerLon, float rangeNm) {
  constexpr float radiansPerDegree = 0.017453292519943295f;
  const float eastNm = remainderf(lon - centerLon, 360.0f) * cosf(centerLat * radiansPerDegree) * 60.0f;
  const float northNm = (lat - centerLat) * 60.0f;
  const float scale = rangeNm > 0.0f ? (float)R / rangeNm : 0.0f;
  return {(int16_t)(CX + (int)lroundf(eastNm * scale)),
          (int16_t)(CY - (int)lroundf(northNm * scale))};
}

void begin() {
  page = Page::Scope;
  lastFrame = millis();
  const auto* saved = airport_db::find(store::radar_airport().c_str());
  setStation(saved ? saved : airport_db::find("SJW"));
  /* 读取 NVS 里保存的设置 */
  rangeIndex = store::radar_setting("range", 2);
  if (rangeIndex >= sizeof(RANGES_NM) / sizeof(RANGES_NM[0])) rangeIndex = 2;
  g_filter = (uint8_t)store::radar_setting("filter", 0);
  if (g_filter > 2) g_filter = 0;
  g_trail = store::radar_setting("trail", 1) != 0;
  g_callsignLabel = store::radar_setting("label", 0) != 0;
  g_sweep = store::radar_setting("sweep", 1) != 0;
  g_intervalIndex = (uint8_t)store::radar_setting("interval", 0);
  if (g_intervalIndex > 2) g_intervalIndex = 0;
  g_brightnessLevel = (uint8_t)store::radar_setting("bright", 1);
  if (g_brightnessLevel > 2) g_brightnessLevel = 1;
  g_scopeFrame.setPsram(true);
  g_frameReady = g_scopeFrame.createSprite(DYN_W, DYN_H) != nullptr;
  g_scopeSprite.setPsram(true);
  g_spriteReady = g_scopeSprite.createSprite(DYN_W, DYN_H) != nullptr;
  if (!g_spriteReady) {
    LOG_PRINTLN("[RADAR-UI] scope sprite unavailable; using direct redraw fallback");
  }
  /* 设置页整页在 PSRAM 合成后一次推屏, 滚动时没有擦除/文字分离的中间态 */
  g_settingsSprite.setPsram(true);
  g_settingsSpriteReady = g_settingsSprite.createSprite(SCREEN_W, SCOPE_H) != nullptr;
  if (!g_settingsSpriteReady) {
    LOG_PRINTLN("[RADAR-UI] settings sprite unavailable; scrolling may look rough");
  }
  g_staticDirty = true;
  g_scopeDirty = true;
  bool projectionOK = true;
  for (float nm : RANGES_NM) {
    const auto north = projectTarget(station->lat + nm/60, station->lon, station->lat, station->lon, nm);
    const auto east = projectTarget(station->lat, station->lon + nm/(60*cosf(station->lat*0.0174532925f)), station->lat, station->lon, nm);
    projectionOK &= north.y == CY-R && north.x == CX && east.x == CX+R && east.y == CY;
  }
  LOG_PRINTF("[SCOPE] projection=%s center=%d,%d viewport=%dx%d static=%d frame=%d\n",
             projectionOK ? "PASS" : "FAIL", CX,CY,DYN_W,DYN_H,g_spriteReady,g_frameReady);
  const Hit test[] = {{100,100,{}},{116,100,{}}};
  const bool hitOK = nearest(test,2,109,100)==1 && nearest(test,2,107,100)==0 &&
      nearest(test,2,78,100)==0 && nearest(test,2,77,100)==-1 && nearest(test,2,108,100)==1;
  LOG_PRINTF("[PICK] nearest_and_bounds=%s radius=%d\n", hitOK ? "PASS" : "FAIL", HIT_PX);
  const bool sizesOK = symbolStyle("A388","A5").pixels==22 && symbolStyle("B77W","A5").pixels==22 &&
      symbolStyle("A320","A3").pixels==17 && symbolStyle("B737","A3").pixels==17 &&
      symbolStyle("E190","A3").pixels==15 && symbolStyle("C172","A1").pixels==11 &&
      symbolStyle("A32X","A3").cls==AircraftClass::Generic && symbolStyle("","B6").cls==AircraftClass::Uav;
  LOG_PRINTF("[SYMBOL] mapping=%s\n", sizesOK ? "PASS" : "FAIL");
  const bool navOK = checkNavigation();
  gpsEnabled = store::radar_setting("gps",0)!=0;
  LOG_PRINTF("[GPS] follow=%d settings_rows=%d max_scroll=%d\n",gpsEnabled,SET_COUNT,settingsMaxScroll());
  gps::begin();
  LOG_PRINTF("[NAV] coordinate replay=%s edges=8 drag=1 display=%dx%d\n",
             navOK ? "PASS" : "FAIL", lcd.width(), lcd.height());
  radar_data::setPollInterval(INTERVALS_MS[g_intervalIndex]);
  LOG_PRINTF("[RADAR-UI] settings: range=%gNM filter=%u trail=%u label=%u sweep=%u interval=%ums\n",
             (double)RANGES_NM[rangeIndex], g_filter, g_trail ? 1 : 0,
             g_callsignLabel ? 1 : 0, g_sweep ? 1 : 0,
             (unsigned)INTERVALS_MS[g_intervalIndex]);
}

void loop() {
  radar_data::copySnapshot(g_view);
  aircraft_photo::noteTime(g_view.serverNow);
  const size_t beforeFilter = g_view.count;
  applyFilter(g_view);
  int x = 0, y = 0;
  const bool pressed = lcd.getTouch(&x, &y);
  if (bootArmed && millis()-bootTapMs >= BOOT_WINDOW_MS) {
    cancelBoot("timeout");
    if (touch.down && settingsRow(touch.y) == SET_BOOT) touch.dragging = true;
  }
  // A real idle sample must not release a diagnostic contact between replay stages.
  if (!touch.replaying) onTouch(pressed, x, y);
  boardCheck(pressed);
  updateGps();

  const int chosen = selectedIndex(g_view);

  if (g_staticDirty) drawStaticFrame();

  const char* banner = "";
  if (!g_view.count) {
    if (WiFi.status()!=WL_CONNECTED) banner = "网络离线, 自动重试";
    else if (g_view.httpStatus==429) banner = "接口限流, 稍后重试";
    else if (!strcmp(g_view.lastError,"dns")) banner = "DNS 解析失败, 重试中";
    else if (!strcmp(g_view.lastError,"tls")) banner = "TLS 连接失败, 重试中";
    else if (g_view.httpStatus<0) banner = "数据连接失败, 重试中";
    else if (g_view.lastError[0]) banner = "数据异常, 重试中";
    else if (!g_view.successCount) banner = "等待航班数据";
    else banner = beforeFilter ? "过滤后无目标" : "暂无有效目标";
  }
  if (strcmp(g_scopeBanner, banner) != 0) {
    strncpy(g_scopeBanner, banner, sizeof(g_scopeBanner) - 1);
    g_scopeBanner[sizeof(g_scopeBanner) - 1] = '\0';
    g_scopeDirty = true;
  }
  if (page == Page::Scope) {
    static uint32_t snapshot = 0;
    static size_t count = 0;
    const uint32_t now = millis();
    const bool tick = (scopeCheck.active || g_sweep) && now - lastFrame >= FRAME_MS;
    if (g_scopeDirty || selectionDirty || tick || snapshot != g_view.successCount || count != g_view.count) {
      if (g_scopeDirty) refreshScopeSprite();
      if (tick) {
        lastFrame = now;
        if (g_sweep) sweepDeg = fmodf(sweepDeg + 12.0f, 360.0f);
      }
      snapshot = g_view.successCount;
      count = g_view.count;
      drawDynamicScope(g_view, chosen);
    }
  }

  updateHeaderValues();
  if (page == Page::Settings) {
    if (editing) {
      if (g_settingsDirty) drawAirportEditor();
      g_settingsDirty = false;
      return;
    }
    /* 设置页只在内容变化时重画, 每 2 秒刷新网络与内存行 */
    if (millis() - g_settingsRefreshMs > 2000) {
      g_settingsRefreshMs = millis();
      updateSettingsStatus();
    }
    if (g_settingsDirty) {
      /* 滚动时按 60 ms 节流, 避免每个触摸采样都推一次整页 */
      const uint32_t now = millis();
      if (!touch.dragging || now - g_settingsRenderMs >= 60) {
        drawSettingsPage();
        g_settingsDirty = false;
      }
    }
  } else if (page == Page::Flights || page == Page::List) {
    drawBoard(g_view);
  } else if (page == Page::Details) {
    drawDetails(g_view);
  } else {
    updateInfoPanel(g_view, chosen);
    if (selectionDirty) {
      LOG_PRINTF("[PICK] selected=%d panel=%s\n", chosen >= 0, g_fieldCache[F_CALLSIGN]);
      selectionDirty = false;
    }
  }
}
} // namespace radar
