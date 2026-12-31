#include "ui_visual.h"

#include <esp_heap_caps.h>
#include <math.h>
#include <string.h>

#include "audio.h"
#include "audio_scope.h"
#include "log.h"
#include "radio_config.h"
#include "scope_map.h"

namespace {

/*
 * V1.0.25 —— 专业 SDR (软件无线电) 频谱仪渲染
 * ============================================================
 * 频谱折线:
 *   - 取消 X 轴相邻频点的平滑: 直接按 FFT 原始频点画折线,
 *     人声/音乐的基频与泛音呈一根根针状尖峰, 不再连成扁平平台;
 *   - 时间轴用 "快攻慢放" 包络 (Attack 0.85 / Decay 0.20):
 *     信号突然变强立刻冲上去, 回落时缓慢下降;
 *   - 底部 -55dB 基准线叠加 ±1.5dB 随机抖动 -> "毛茸茸"的底噪线;
 *   - 折线本体 2px 亮青 #00F0FF; 下方只铺 25% 深青蓝半透明填充,
 *     网格能透出来, 一眼看清信号强弱落差;
 *   - 另加 1px 品红 #FF4081 峰值保持线, 每秒下降 4dB;
 *   - 背景暗灰青 #1E2D3D 虚线网格: 水平 0/-20/-40/-60 dB + 垂直频率刻度。
 *
 * 瀑布图:
 *   - 每次只下滚 1 像素 (约 10 行/秒), 帧间 EMA 轻微平滑 ->
 *     连续的纵向彩色光柱/雨滴轨迹, 不再是横向碎裂的雪花;
 *   - 底噪门限以下全部压成极深藏蓝 #030816。
 *
 * 频率轴 (分段对数): 100Hz~3kHz 占横轴前 60% (人声/音乐谐波集中区),
 *   3kHz~20kHz 占后 40%; 折线与瀑布共用同一套换算, 频率轴严格对齐。
 *
 * 内存: 状态数组与纹理全部放 PSRAM, 内部静态 RAM 本轮净变化 0。
 */

/* 频带数: 96 个对数频带 (V1.0.24 是 48), 低频谐波才分得开 */
constexpr int kBars = 96;

/* 状态数组的最大长度 (折线/瀑布宽度上限) */
constexpr int kMaxW = 512;

/* 帧率: 折线 ~12fps, 瀑布 ~10fps (每次只下滚 1 像素) */
constexpr uint32_t kTracePeriodMs = (uint32_t)SCOPE_TRACE_MS;
constexpr uint32_t kFallPeriodMs  = (uint32_t)SCOPE_FALL_MS;
constexpr int      kFallRowsPerTick = 1;

/* 瀑布帧间 EMA (轻微平滑, 形成纵向光柱) */
constexpr float kFallEma = 0.30f;

/* 折线填充渐变的级数 */
constexpr int kFillRampN = 24;

/* ---------------- V1.0.49 柱状频谱 ---------------- */
/*
 * 柱状图与折线**共用同一份频谱数据** (s_env 快攻慢放包络), 不新增 FFT、
 * 不新增滤波算法, 只是多画一层柱子:
 *   - 柱子底边贴绘图区下沿, 高度走现成的 scopemap::height_level (与折线同一把尺);
 *   - 每根柱子按**自身高度**分 4 档配色 (深蓝 -> 蓝 -> 亮青 -> 蓝紫),
 *     蓝紫只留给最高的少数几根 (强峰), 整屏大面积仍是青蓝;
 *   - 每根柱子再叠一层帧间 EMA (与瀑布同思路, 0.35), 消掉逐帧跳动/闪烁;
 *   - 排布 4px 柱宽 + 2px 缝 (柱距 6px), 疏密适中, 不糊成一片。
 */
const int   kBarPitch = 6;       /* 柱距: 4px 柱 + 2px 缝 */
const int   kBarW     = 4;       /* 柱宽 */
const int   kMaxBars  = 128;     /* 状态数组上限 (430/6 = 71 根) */
const float kBarEma   = 0.35f;   /* 帧间平滑系数 */

/*
 * 瀑布色表 (原生 RGB565): V1.0.49 改深蓝灰基调 + 青蓝主色。
 * 暖色整体后移: 琥珀只在 94% 以上出现, 80%~94% 是亮青, 蓝紫做过渡,
 * 配合 SPEC_COLOR_GAMMA(>1) 压暗中段 -> 中段不再暖褐发闷。
 *   0~30%  #05080C 近黑      -> 底噪区几乎全黑
 *   30~55% #0B1E30 深海蓝
 *   55~80% #10465C 青蓝      -> 人声/鼓点的主要着色区间
 *   80~94% #1C8A9C 亮青
 *   94~100%#6C6BD8 -> #F2B24C 蓝紫过渡 -> 琥珀(只有真正的峰值才到)
 */
const uint16_t kSdRamp[6] = {
  0x0041,   /* 0.00 #05080C 近黑 */
  0x08E6,   /* 0.30 #0B1E30 深海蓝 */
  0x122B,   /* 0.55 #10465C 青蓝 */
  0x1C53,   /* 0.80 #1C8A9C 亮青 */
  0x6B63,   /* 0.94 #6C6BD8 蓝紫过渡 */
  0xF589    /* 1.00 #F2B24C 琥珀(只有峰值才到) */
};
const float kSdKnot[6] = { 0.00f, 0.30f, 0.55f, 0.80f, 0.94f, 1.00f };

LGFX* g_gfx = nullptr;
int s_traceX = 0, s_traceY = 0, s_traceW = 0, s_traceH = 0;
int s_fallX = 0, s_fallY = 0, s_fallW = 0, s_fallH = 0;

/* PSRAM 状态块: env/tgt/peak/noise/xs/ys/yp 各 kBars 个, ycol/ema 各 kMaxW 个 */
float* s_env = nullptr;    /* kBars: 快攻慢放包络后的 dBFS */
float* s_tgt = nullptr;    /* kBars: 本帧原始 dBFS (只作为包络的输入; 瀑布用的是包络后的 s_env) */
float* s_peak = nullptr;   /* kBars: 峰值保持 dBFS */
float* s_noise = nullptr;  /* kBars: 底噪基准 dBFS (带抖动) */
float* s_xs = nullptr;     /* 2*kBars: 频带 -> 屏幕点列坐标 (对称时左右各一份) */
float* s_ys = nullptr;     /* 2*kBars: 频带 -> 行坐标 (信号) */
float* s_yp = nullptr;     /* 2*kBars: 频带 -> 行坐标 (峰值保持) */
float* s_ycol = nullptr;   /* kMaxW: 每列的曲线行 (填充用) */
float* s_ema = nullptr;    /* kMaxW: 瀑布每列的 EMA */
float* s_barEma = nullptr; /* kMaxBars: 柱状频谱每根柱子的 EMA */

uint16_t* s_trace = nullptr;         /* PSRAM: 折线纹理 (RGB565) */
uint16_t* s_fall  = nullptr;         /* PSRAM: 瀑布纹理 (RGB565) */
uint16_t s_lut[256];                  /* 瀑布热力 LUT */
uint16_t s_fillRamp[kFillRampN];     /* 折线填充渐变 */

bool     s_playing = false;
uint8_t  s_level = 0;
uint32_t s_rng = 0x2545F491u;
uint32_t s_lastTrace = 0;
uint32_t s_lastFall = 0;
bool     s_ready = false;
bool     s_realMode = false;   /* 是否已经拿到过真实音频频谱 */

/*
 * V1.0.28 诊断: 频带 dBFS 分布直方图 (标定映射的唯一依据)。
 *
 * V1.0.29b: 桶边界整体下移到**真实 dBFS 刻度**。之前 audio_scope.cpp 少做一次
 * 满刻度归一, 整条标尺偏高 90.31 dB, 原来的 <-70..>=-10 桶根本罩不住真实分布
 * (真实频带集中在 -90..-20 dBFS), 直方图全挤在头两桶里, 没法标定。
 * 现在按 15 dB 一档覆盖 -100..-10。
 * 分桶边界 (dBFS): <-100, -100..-85, -85..-70, -70..-55, -55..-40, -40..-25, -25..-10, >=-10
 */
constexpr int kDbBuckets = 8;
const float kDbEdge[9] = { -1e9f, -100.0f, -85.0f, -70.0f, -55.0f, -40.0f, -25.0f, -10.0f, 1e9f };
uint32_t s_dbEnv[8];      /* 本窗内环境值(env)的频带计数 */
uint32_t s_dbPeak[8];     /* 本窗内峰值保持(peak)的频带计数 */
uint32_t s_dbAccMs = 0;
uint32_t s_dbFrames = 0;
float    s_dbMin = 1e9f;
float    s_dbMax = -1e9f;

/* xorshift32 -> 0..1 */
inline float rnd01() {
  s_rng ^= s_rng << 13;
  s_rng ^= s_rng >> 17;
  s_rng ^= s_rng << 5;
  return (float)(s_rng & 0xFFFFFF) / 16777215.0f;
}

/*
 * 本项目既有约定 (src/ui_font.cpp V0.5.2, 实机验证):
 *   pushImage(uint16_t*) 接受的缓冲是 **swap565 线序**, 颜色常量是原生 RGB565。
 *   所以这里合成时就写成 swap565 线序, 推送时用普通的 const uint16_t*。
 */
inline uint16_t swap565v(uint16_t v) {
  return (uint16_t)((v >> 8) | (v << 8));
}

/* RGB565 线性插值 */
inline uint16_t lerp565(uint16_t a, uint16_t b, uint8_t t) {
  const int ar = (a >> 11) & 0x1F, ag = (a >> 5) & 0x3F, ab = a & 0x1F;
  const int br = (b >> 11) & 0x1F, bg = (b >> 5) & 0x3F, bb = b & 0x1F;
  const int r  = ar + ((br - ar) * t) / 255;
  const int g  = ag + ((bg - ag) * t) / 255;
  const int bl = ab + ((bb - ab) * t) / 255;
  return (uint16_t)(((r & 0x1F) << 11) | ((g & 0x3F) << 5) | (bl & 0x1F));
}

/* 按 alpha 把 fg 混到 bg 上 (RGB565 直写没有 alpha 通道, 只能预先混好) */
inline uint16_t mix565(uint16_t bg, uint16_t fg, uint8_t a) {
  const int ia = 255 - a;
  const int r  = (int)(((bg >> 11) & 0x1F) * ia + ((fg >> 11) & 0x1F) * a) / 255;
  const int g  = (int)(((bg >>  5) & 0x3F) * ia + ((fg >>  5) & 0x3F) * a) / 255;
  const int b  = (int)(((bg      ) & 0x1F) * ia + ((fg      ) & 0x1F) * a) / 255;
  return (uint16_t)(((r & 0x1F) << 11) | ((g & 0x3F) << 5) | (b & 0x1F));
}

/* 瀑布色表 LUT: 显示级别 -> 颜色 (256 级, 绘制时只查表) */
void build_lut() {
  for (int i = 0; i < 256; ++i) {
    const float t = (float)i / 255.0f;
    int k = 0;
    while (k < 4 && t > kSdKnot[k + 1]) ++k;
    const float a = kSdKnot[k], b = kSdKnot[k + 1];
    float u = (t - a) / (b - a);
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    s_lut[i] = swap565v(lerp565(kSdRamp[k], kSdRamp[k + 1], (uint8_t)(u * 255.0f)));
  }
}

/*
 * 折线填充渐变: 极低透明度的暗青 (18% -> 12%)。
 * (RGB565 没有 alpha, 这里的"半透明"就是把底色与填充色预先混合好)
 * 填充只做一点体积感, 视觉重心交给跳动的尖峰和瀑布轨迹。
 */
void build_fill_ramp() {
  for (int i = 0; i < kFillRampN; ++i) {
    const float t = (float)i / (float)(kFillRampN - 1);
    const float a = (0.18f - 0.06f * t) * 255.0f;
    s_fillRamp[i] = swap565v(mix565(COLOR_SDR_BG, COLOR_SDR_FILL, (uint8_t)a));
  }
}

/* 软件画线 (只进内存缓冲, 最后整块推屏) */
inline void plot_px(uint16_t* buf, int w, int h, int x, int y, uint16_t c) {
  if (x < 0 || x >= w || y < 0 || y >= h) return;
  buf[(size_t)y * w + x] = c;
}

/* 显示点 -> 频带下标 (对称模式下左半是频带倒序: 高频在左, 低频在中点) */
inline int disp_band(int d) {
#if SPEC_SYMMETRIC
  return (d < kBars) ? (kBars - 1 - d) : (d - kBars);
#else
  return d;
#endif
}

/* Bresenham 直线 */
void plot_line(uint16_t* buf, int w, int h, int x0, int y0, int x1, int y1, uint16_t c) {
  const int dx = abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
  const int dy = -abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    plot_px(buf, w, h, x0, y0, c);
    if (x0 == x1 && y0 == y1) break;
    const int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

/*
 * V1.0.25 频谱演化 (全部在 dB 域做, 与听感一致):
 *   1) 有真实音频 -> 用 96 个对数频带的 dBFS 值;
 *   2) 还没收到音频 -> "广播状"随机频谱兜底 (屏幕不空白);
 *   3) 曾经有过数据但这轮没有新块 (暂停/卡顿) -> 缓慢回落;
 * 然后统一走: 快攻慢放包络 -> 底噪抖动 -> 峰值保持。
 */
void update_spectrum(uint32_t dtms) {
  uint8_t bins[kBars];
  bool got = false;
  if (scope::hasAudio()) {
    got = scope::spectrum(bins, kBars, audio::sample_rate());
  }

  if (got) {
    s_realMode = true;
    for (int i = 0; i < kBars; ++i) {
      s_tgt[i] = (float)bins[i] - 100.0f;     /* dBFS */
    }
  } else if (!s_realMode) {
    /*
     * 兜底: 低频高、高频低的"广播状"随机频谱 + 随机尖峰,
     * 走同一套快攻慢放包络, 看着像真的频谱而不是空白屏。
     */
    for (int i = 0; i < kBars; ++i) {
      const float p = (float)i / (float)(kBars - 1);
      /*
       * V1.0.29b: 兜底频谱也换到真实 dBFS 刻度 (老代码那几个数字是错刻度下的,
       * 归一化修复之后会整体掉到框底看不见了)。
       * 低频主峰约 -48dBFS (框体 ~29%), 高频落到 -76dBFS (贴底噪线 ~15%),
       * 随机尖峰最高到 -26dBFS (框体 ~54%) —— 和真机常态一个量级。
       */
      float target = -48.0f - 28.0f * p + (rnd01() - 0.5f) * 10.0f;
      if (rnd01() > 0.90f) target += 22.0f * rnd01();
      s_tgt[i] += (target - s_tgt[i]) * 0.30f;
      if (s_tgt[i] < -92.0f) s_tgt[i] = -92.0f;
      if (s_tgt[i] > -12.0f) s_tgt[i] = -12.0f;
    }
  } else {
    /* 有过真实数据但这轮没有新块 (暂停/卡顿): 缓慢回落 */
    const float drop = 6.0f * (float)dtms / 1000.0f;
    for (int i = 0; i < kBars; ++i) {
      s_tgt[i] -= drop;
      if (s_tgt[i] < -92.0f) s_tgt[i] = -92.0f;
    }
  }

  /* 快攻慢放: 冲上去快 (0.85), 落下来慢 (0.20) */
  const float atk = (float)SCOPE_ATTACK;
  const float dec = (float)SCOPE_DECAY;
  for (int i = 0; i < kBars; ++i) {
    const float e = s_env[i];
    const float k = (s_tgt[i] > e) ? atk : dec;
    s_env[i] = e + (s_tgt[i] - e) * k;
  }

  /*
   * 底噪线抖动: **像素级** ±2px (不跟 dB 映射缩放, 所以不管怎么调增益,
   * 噪声底线都只是"毛茸茸"的一点点起伏, 不会突然跳到半空)。
   */
  for (int i = 0; i < kBars; ++i) {
    s_noise[i] += (rnd01() - 0.5f) * 1.2f;
    if (s_noise[i] >  (float)SPEC_NOISE_JIT_PX) s_noise[i] =  (float)SPEC_NOISE_JIT_PX;
    if (s_noise[i] < -(float)SPEC_NOISE_JIT_PX) s_noise[i] = -(float)SPEC_NOISE_JIT_PX;
  }

  /* 峰值保持: 抓住每个频带的历史最高, 每秒下降 4dB */
  const float decay = (float)SCOPE_PEAK_DECAY_DB_S * (float)dtms / 1000.0f;
  const float floorDb = (float)SCOPE_NOISE_DB - 4.0f;
  for (int i = 0; i < kBars; ++i) {
    float p = s_peak[i] - decay;
    if (p < s_env[i]) p = s_env[i];
    if (p < floorDb) p = floorDb;
    s_peak[i] = p;
  }

  /*
   * V1.0.28 诊断: 统计 96 个频带的 dBFS 分布 (环境值 + 峰值保持), 每 5 秒一行。
   * 频谱高度/颜色的标定常数要按**实测分布**定, 这一行就是标定依据。
   */
  for (int i = 0; i < kBars; ++i) {
    const float de = s_env[i];
    if (de < s_dbMin) s_dbMin = de;
    if (de > s_dbMax) s_dbMax = de;
    int be = 0;
    while (be < kDbBuckets - 1 && de >= kDbEdge[be + 1]) ++be;
    s_dbEnv[be]++;
    const float dp = s_peak[i];
    int bp = 0;
    while (bp < kDbBuckets - 1 && dp >= kDbEdge[bp + 1]) ++bp;
    s_dbPeak[bp]++;
  }
  s_dbFrames++;
  s_dbAccMs += dtms;
  if (s_dbAccMs >= 5000) {
    s_dbAccMs = 0;
    LOG_PRINTF("[SPEC] env=%u,%u,%u,%u,%u,%u,%u,%u peak=%u,%u,%u,%u,%u,%u,%u,%u min=%.1f max=%.1f n=%u\n",
               s_dbEnv[0], s_dbEnv[1], s_dbEnv[2], s_dbEnv[3],
               s_dbEnv[4], s_dbEnv[5], s_dbEnv[6], s_dbEnv[7],
               s_dbPeak[0], s_dbPeak[1], s_dbPeak[2], s_dbPeak[3],
               s_dbPeak[4], s_dbPeak[5], s_dbPeak[6], s_dbPeak[7],
               s_dbMin, s_dbMax, s_dbFrames);
    memset(s_dbEnv, 0, sizeof(s_dbEnv));
    memset(s_dbPeak, 0, sizeof(s_dbPeak));
    s_dbFrames = 0;
    s_dbMin = 1e9f;
    s_dbMax = -1e9f;
  }
}

/*
 * V1.0.49 柱状频谱: 画进折线纹理缓冲 (与折线/网格同一张图, 一次推屏)。
 *
 * 高度来源 = 现有 s_env 包络 + 现有 scopemap::height_level 映射,
 * 与折线/瀑布同一把尺; 每根柱子独立 EMA 平滑, 画面稳定不跳动。
 */
void render_bars(uint16_t* buf, int w, int h) {
  if (!s_env || !s_barEma) return;
  const int nbars = w / kBarPitch;
  if (nbars <= 0 || nbars > kMaxBars) return;

  /* 4 档柱色: 深蓝 -> 蓝 -> 亮青 -> 蓝紫 (蓝紫只给最高的强峰) */
  const uint16_t ramp[4] = {
    swap565v(COLOR_BAR_LOW), swap565v(COLOR_BAR_MID),
    swap565v(COLOR_BAR_TOP), swap565v(COLOR_ACCENT3)
  };
  const float span = (float)(h - 1);

  for (int j = 0; j < nbars; ++j) {
    const int x0 = j * kBarPitch;
    if (x0 + kBarW > w) break;
    const int cx = x0 + kBarW / 2;

    /* 柱子中心列 -> 频带 (与瀑布同源: sym_u -> pos_freq -> band_index) */
    const float p = SPEC_SYMMETRIC ? scopemap::sym_u(cx, w)
                                   : ((float)cx / (float)(w - 1));
    const float hz = scopemap::pos_freq(p);
    const float fb = scopemap::band_index(hz, kBars);
    int i0 = (int)floorf(fb);
    float fr = fb - (float)i0;
    if (i0 < 0) { i0 = 0; fr = 0.0f; }
    if (i0 > kBars - 2) { i0 = kBars - 2; fr = 1.0f; }
    const float db = s_env[i0] * (1.0f - fr) + s_env[i0 + 1] * fr;

    /* 帧间 EMA: 与瀑布同款平滑, 柱子不跳 */
    float e = s_barEma[j] + (db - s_barEma[j]) * kBarEma;
    s_barEma[j] = e;

    /* 高度: 与折线同一把尺 (低于门限回落到底噪线) */
    float y;
    if (e <= (float)SPEC_DB_MIN) {
      y = (1.0f - (float)SPEC_NOISE_Y) * span;
    } else {
      y = (1.0f - scopemap::height_level(e)) * span;
    }
    int yTop = (int)(y + 0.5f);
    if (yTop < 0) yTop = 0;
    if (yTop > h - 1) yTop = h - 1;

    /* 按自身高度分档 (蓝紫只给 >=78% 的强峰) */
    const float frac = (float)(h - 1 - yTop) / (float)(h - 1);
    int tier = 0;
    if (frac >= 0.78f)      tier = 3;
    else if (frac >= 0.55f) tier = 2;
    else if (frac >= 0.30f) tier = 1;
    const uint16_t cLow  = ramp[tier];
    const uint16_t cHigh = ramp[(tier < 3) ? (tier + 1) : 3];

    /* 上 1/3 用高一档的颜色 -> 每根柱子自带一层竖向渐变 */
    const int ySplit = yTop + (h - 1 - yTop) / 3;
    for (int yy = yTop; yy < h; ++yy) {
      const uint16_t c = (yy < ySplit) ? cHigh : cLow;
      uint16_t* row = buf + (size_t)yy * w;
      for (int dx = 0; dx < kBarW; ++dx) row[x0 + dx] = c;
    }
  }
}

/*
 * 频谱折线图 (V1.0.25 SDR 形态):
 *   底色 -> 半透明填充 -> 虚线网格 -> 峰值保持线 -> 亮色轮廓。
 * 全部在 PSRAM 缓冲里用软件画好, 再一次 pushImage 推上屏 ——
 * 屏上不会出现"清屏-画线"中间态, 也不会频繁整屏刷新。
 */
void render_trace() {
  if (!s_trace || !s_env) return;
  const int w = s_traceW, h = s_traceH;
  if (w <= 2 || h <= 2) return;
  uint16_t* buf = s_trace;

  /* 底色 */
  const uint16_t bg = swap565v(COLOR_SDR_BG);
  for (int i = 0, n = w * h; i < n; ++i) buf[i] = bg;

  const float span = (float)(h - 1);
  const float cxf = (float)(w - 1) * 0.5f;      /* 绘图区中点 */
  const int npts = SPEC_SYMMETRIC ? (kBars * 2) : kBars;

  /*
   * 频带 -> 屏幕点。
   *   SPEC_SYMMETRIC=1 (中心镜像): **中点 = 100Hz (低频主峰)**, 向左右两侧
   *     展开到 20kHz (高频边缘), 同一频带左右各出现一次 -> 折线严格左右对称;
   *   SPEC_SYMMETRIC=0 (普通): 100Hz 在左, 20kHz 在右。
   * 两种模式用的都是同一套 freq_pos 分段对数换算, 与网格线、与瀑布严格一致。
   */
  for (int i = 0; i < kBars; ++i) {
    const float hz = scopemap::band_center_hz(i, kBars);
    const float p = scopemap::freq_pos(hz);
    const float db = s_env[i];
    float y;
    if (db <= (float)SPEC_DB_MIN) {
      /* 低于阈值: 压回底噪线, 只留 ±2px 微抖动 */
      y = (1.0f - (float)SPEC_NOISE_Y) * span + s_noise[i];
    } else {
      y = (1.0f - scopemap::height_level(db)) * span;
    }
    const float yp = (1.0f - scopemap::height_level(s_peak[i])) * span;
    if (SPEC_SYMMETRIC) {
      const int li = kBars - 1 - i;            /* 左半: 频带倒序 (高频在左缘) */
      s_xs[li] = cxf * (1.0f - p);
      s_ys[li] = y;
      s_yp[li] = yp;
      s_xs[kBars + i] = cxf * (1.0f + p);
      s_ys[kBars + i] = y;
      s_yp[kBars + i] = yp;
    } else {
      s_xs[i] = p * (float)(w - 1);
      s_ys[i] = y;
      s_yp[i] = yp;
    }
  }

  /*
   * 折线光栅化到每一列: 相邻频带之间**直接线性插值**, 不做任何空间平滑,
   * 所以 FFT 原始的锐利锯齿与针状尖峰会原样保留。
   */
  for (int x = 0; x < w; ++x) s_ycol[x] = -1.0f;
  for (int d = 0; d < npts - 1; ++d) {
    int x0 = (int)(s_xs[d] + 0.5f);
    int x1 = (int)(s_xs[d + 1] + 0.5f);
    if (x0 < 0) x0 = 0;
    if (x1 > w - 1) x1 = w - 1;
    if (x1 <= x0) {
      if (s_ycol[x0] < 0.0f || s_ys[d] < s_ycol[x0]) s_ycol[x0] = s_ys[d];
      continue;
    }
    const float inv = 1.0f / (float)(x1 - x0);
    for (int x = x0; x <= x1; ++x) {
      const float yy = s_ys[d] + (s_ys[d + 1] - s_ys[d]) * ((float)(x - x0) * inv);
      if (s_ycol[x] < 0.0f || yy < s_ycol[x]) s_ycol[x] = yy;
    }
  }
  /* 补齐没有折线经过的列 (对称模式的中缝与两端各留几个像素) */
  float lastY = -1.0f;
  for (int x = 0; x < w; ++x) {
    if (s_ycol[x] >= 0.0f) lastY = s_ycol[x];
    else if (lastY >= 0.0f) s_ycol[x] = lastY;
  }
  lastY = -1.0f;
  for (int x = w - 1; x >= 0; --x) {
    if (s_ycol[x] >= 0.0f) lastY = s_ycol[x];
    else if (lastY >= 0.0f) s_ycol[x] = lastY;
  }

  /* 折线下方: 极低透明度的暗青渐变 (18% -> 12%) */
  for (int x = 0; x < w; ++x) {
    int yTop = (int)(s_ycol[x] + 0.5f);
    if (yTop < 0) yTop = 0;
    if (yTop > h - 1) yTop = h - 1;
    const int depth = h - 1 - yTop;
    if (depth <= 0) continue;
    const float inv = (float)(kFillRampN - 1) / (float)depth;
    for (int y = yTop; y < h; ++y) {
      int idx = (int)((float)(y - yTop) * inv);
      if (idx < 0) idx = 0;
      if (idx >= kFillRampN) idx = kFillRampN - 1;
      buf[(size_t)y * w + x] = s_fillRamp[idx];
    }
  }

  /*
   * 暗灰青虚线网格: 水平 dB 刻度 (0/-20/-40/-60) + 垂直频率刻度。
   * 网格画在填充之上 (RGB565 没有 alpha), 这样半透明填充也压不住刻度线。
   */
  const uint16_t cGrid = swap565v(COLOR_SDR_GRID);
  /* 四级 dB 网格 (0/-20/-40/-60); ui.cpp 那边同位置的标签会自动跳过挨太近的 */
  const int dbLevels[4] = { 0, -20, -40, -60 };
  for (int k = 0; k < 4; ++k) {
    const float lvl = scopemap::height_level((float)dbLevels[k]);
    const int y = (int)((1.0f - lvl) * span + 0.5f);
    if (y < 0 || y >= h) continue;
    for (int x = 0; x < w; ++x) {
      if (((x + k) / 3) & 1) continue;          /* 3 实 3 虚 */
      buf[(size_t)y * w + x] = cGrid;
    }
  }
  const float gridHz[5] = { 100.0f, 1000.0f, 3000.0f, 10000.0f, 20000.0f };
  for (int k = 0; k < 5; ++k) {
    const float p = scopemap::freq_pos(gridHz[k]);
    float gx[2];
    int ng = 1;
    if (SPEC_SYMMETRIC) {
      gx[0] = cxf * (1.0f - p);
      gx[1] = cxf * (1.0f + p);
      ng = (p < 0.01f) ? 1 : 2;                /* 中点那条只画一次 */
    } else {
      gx[0] = p * (float)(w - 1);
    }
    for (int g = 0; g < ng; ++g) {
      const int x = (int)(gx[g] + 0.5f);
      if (x < 0 || x >= w) continue;
      for (int y = 0; y < h; ++y) {
        if (((y + k) / 3) & 1) continue;
        buf[(size_t)y * w + x] = cGrid;
      }
    }
  }

  /* V1.0.49: 柱状频谱 (叠在网格之上、折线之下) */
  render_bars(buf, w, h);

  /*
   * 折线本体: 信号段 2px 亮青 #00F0FF;
   * 落到底噪线的段用 1px 暗色, 形成"毛茸茸"的噪声底线。
   */
  const uint16_t cTrace = swap565v(COLOR_SDR_TRACE);
  const uint16_t cNoise = swap565v(COLOR_SDR_NOISE);
  for (int d = 0; d < npts - 1; ++d) {
    const int x0 = (int)(s_xs[d] + 0.5f), y0 = (int)(s_ys[d] + 0.5f);
    const int x1 = (int)(s_xs[d + 1] + 0.5f), y1 = (int)(s_ys[d + 1] + 0.5f);
    const bool noise = (s_env[disp_band(d)] <= (float)SPEC_DB_MIN);
    const uint16_t c = noise ? cNoise : cTrace;
    plot_line(buf, w, h, x0, y0, x1, y1, c);
    if (!noise) plot_line(buf, w, h, x0, y0 - 1, x1, y1 - 1, c);   /* 加粗到 2px */
  }

  /*
   * 峰值保持线: 品红 1px, 慢慢向下淌。
   * 画在轮廓线之后 —— SDR 频谱仪的灵魂特征, 必须始终能看见。
   */
  const uint16_t cPeak = swap565v(COLOR_SDR_PEAK);
  for (int d = 0; d < npts - 1; ++d) {
    plot_line(buf, w, h,
              (int)(s_xs[d] + 0.5f), (int)(s_yp[d] + 0.5f),
              (int)(s_xs[d + 1] + 0.5f), (int)(s_yp[d + 1] + 0.5f), cPeak);
  }

  /* 推送: 缓冲里已经是 swap565 线序, 用普通 uint16_t* 传 (项目既有约定) */
  g_gfx->pushImage(s_traceX, s_traceY, s_traceW, s_traceH, s_trace);
}

/*
 * 瀑布: 纹理在 PSRAM 内每帧只向下滚动 1 像素, 再整块推到屏上。
 *
 * 关键约定 (V1.0.25b 实机反馈修正):
 *   - 行跨度 stride = s_fallW * sizeof(uint16_t) = 430*2 = 860 字节/行;
 *     像素格式就是 RGB565 (uint16_t), 与 pushImage(uint16_t*) 的线序约定一致
 *     (缓冲里存 swap565 线序, 颜色常量是原生 RGB565), 所以不会串列/错色;
 *   - **最新一行写在最顶部**, 旧像素整体向下搬移 —— 纵向轨迹肉眼可见地往下走;
 *   - 每列做帧间 EMA -> 连续音符拉出连贯的纵向光柱/雨滴轨迹;
 *   - 用的是包络后的值 (不是瞬时原始值), 轨迹才不会碎成横向雪花。
 */
void update_waterfall(uint32_t dtms) {
  (void)dtms;
  if (!s_fall || !g_gfx || !s_ema) return;
  const int rows = kFallRowsPerTick;
  if (rows > s_fallH) return;

  /*
   * 旧像素整体向下搬移 rows 行 (memmove 允许源/目标重叠)
   *
   * V1.0.27 修**致命越界写** (V1.0.26 实机崩溃: MMU entry fault / PC=0):
   *   s_fall 是 uint16_t*, 指针加法按**元素**算 —— 原来 `s_fall + rows*rowBytes`
   *   把"字节数"当成了"元素个数", 实际偏移翻倍 (860 元素 = 1720 字节),
   *   而 memmove 的长度却是字节数 -> 实际写到了 rows 2..54, 而缓冲只有 rows 0..53
   *   -> 越界写 860 字节, 踩坏 PSRAM 相邻堆块 -> MMU entry fault 崩溃退出。
   *   (V1.0.25 是往上卷, 同样的单位错误只造成越界**读**, 所以没崩;
   *    V1.0.26 改成往下卷, 越界读变成了越界**写**, 这才炸。)
   * 修法: 指针算术统一走 uint8_t*, rowBytes 保持字节数。
   */
  const size_t rowBytes = (size_t)s_fallW * sizeof(uint16_t);
  uint8_t* fallBase = (uint8_t*)s_fall;
  memmove(fallBase + (size_t)rows * rowBytes, fallBase,
          (size_t)(s_fallH - rows) * rowBytes);

  /* 最新的一行写进最顶部 */
  uint16_t* dst = s_fall;
  for (int x = 0; x < s_fallW; ++x) {
    /*
     * 像素列 -> 频率 -> 频带 (分数)。
     * 对称模式下用 sym_u(): 中点 = 100Hz, 两端 = 20kHz, 与折线完全同一套
     * 映射 -> 瀑布里的亮斑正好落在上方对应的峰谷上。
     */
    const float p = SPEC_SYMMETRIC ? scopemap::sym_u(x, s_fallW)
                                   : ((float)x / (float)(s_fallW - 1));
    const float hz = scopemap::pos_freq(p);
    const float fb = scopemap::band_index(hz, kBars);
    int i0 = (int)floorf(fb);
    float fr = fb - (float)i0;
    if (i0 < 0) { i0 = 0; fr = 0.0f; }
    if (i0 > kBars - 2) { i0 = kBars - 2; fr = 1.0f; }
    const float db = s_env[i0] * (1.0f - fr) + s_env[i0 + 1] * fr;

    /* 帧间 EMA: 轻微平滑, 让亮点在时间上连成一条纵向轨迹 */
    float e = s_ema[x] + (db - s_ema[x]) * kFallEma;
    s_ema[x] = e;

    /* 底噪门限: 低于 SPEC_DB_MIN 直接落到近黑 (LUT 的 0 级) */
    float cf = scopemap::color_level(e);
    if (cf < 0.0f) cf = 0.0f;
    if (cf > 1.0f) cf = 1.0f;
    dst[x] = s_lut[(int)(cf * 255.0f)];
  }

  /* 局部刷新: 只推瀑布这一块 (不是整屏) */
  g_gfx->pushImage(s_fallX, s_fallY, s_fallW, s_fallH, s_fall);
}

void clear_waterfall() {
  if (!s_fall) return;
  const uint16_t c0 = s_lut[0];          /* #030816 深藏蓝 */
  for (int i = 0, n = s_fallW * s_fallH; i < n; ++i) s_fall[i] = c0;
  if (s_ema) memset(s_ema, 0, (size_t)kMaxW * sizeof(float));
}

void clear_trace() {
  if (!s_trace) return;
  const uint16_t bg = swap565v(COLOR_SDR_BG);
  for (int i = 0, n = s_traceW * s_traceH; i < n; ++i) s_trace[i] = bg;
}

/*
 * 优先放 PSRAM: 内部堆只剩 ~96KB 余量, 不能拿来做纹理缓冲。
 *
 * V1.0.24 修隐患: 尺寸变了先 free 再重新申请 (reTrace / reFall 由 set_layout
 * 比较新旧尺寸后传入)。V1.0.25 再加一块状态数组 (包络/峰值/底噪/EMA),
 * 同样放 PSRAM, 内部静态 RAM 本轮净变化 0。
 */
bool alloc_buffers(bool reTrace, bool reFall) {
  if (!s_traceW || !s_traceH || !s_fallW || !s_fallH) return false;
  /* 状态数组 (ycol/ema) 按 kMaxW 静态分配, 宽度超了就别越界写 */
  if (s_traceW > kMaxW || s_fallW > kMaxW) {
    LOG_PRINTF("[VIS] 绘图区宽度超过 %d, 状态数组放不下", kMaxW);
    return false;
  }

  /* 状态块: env/tgt/peak/noise (4*kBars) + xs/ys/yp (3*2*kBars) + ycol/ema (2*kMaxW) */
  if (!s_env) {
    const size_t nf = (size_t)kBars * 10 + (size_t)kMaxW * 2 + (size_t)kMaxBars;
    s_env = (float*)heap_caps_malloc(nf * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_env) {
      LOG_PRINTF("[VIS] 状态块申请失败 (%u 字节)", (unsigned)(nf * sizeof(float)));
      return false;
    }
    s_tgt   = s_env + kBars;
    s_peak  = s_env + kBars * 2;
    s_noise = s_env + kBars * 3;
    s_xs    = s_env + kBars * 4;        /* 2*kBars */
    s_ys    = s_env + kBars * 6;        /* 2*kBars */
    s_yp    = s_env + kBars * 8;        /* 2*kBars */
    s_ycol  = s_env + kBars * 10;
    s_ema   = s_env + kBars * 10 + kMaxW;
    s_barEma = s_env + kBars * 10 + kMaxW * 2;   /* 柱状频谱的帧间 EMA */
    memset(s_env, 0, nf * sizeof(float));
    for (int i = 0; i < kBars; ++i) {
      s_env[i]   = (float)SCOPE_NOISE_DB;
      s_tgt[i]   = (float)SCOPE_NOISE_DB;
      s_peak[i]  = (float)SCOPE_NOISE_DB;
      s_noise[i] = 0.0f;          /* 像素抖动偏移 */
    }
    for (int i = 0; i < kMaxBars; ++i) s_barEma[i] = (float)SCOPE_NOISE_DB;
  }

  const size_t tb = (size_t)s_traceW * s_traceH * sizeof(uint16_t);
  const size_t fb = (size_t)s_fallW * s_fallH * sizeof(uint16_t);
  if (reTrace && s_trace) { heap_caps_free(s_trace); s_trace = nullptr; }
  if (reFall  && s_fall)  { heap_caps_free(s_fall);  s_fall  = nullptr; }
  if (!s_trace) {
    s_trace = (uint16_t*)heap_caps_malloc(tb, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_trace) { LOG_PRINTF("[VIS] 折线图缓冲申请失败 (%u 字节)", (unsigned)tb); return false; }
  }
  if (!s_fall) {
    s_fall = (uint16_t*)heap_caps_malloc(fb, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_fall) { LOG_PRINTF("[VIS] 瀑布缓冲申请失败 (%u 字节)", (unsigned)fb); return false; }
  }
  LOG_PRINTF("[VIS] 纹理缓冲 折线=%u 瀑布=%u 字节 (PSRAM)", (unsigned)tb, (unsigned)fb);
  clear_trace();
  clear_waterfall();
  return true;
}

} // namespace

namespace uivis {

void begin(LGFX* gfx) {
  g_gfx = gfx;
  build_lut();
  build_fill_ramp();
  s_ready = true;
}

void set_layout(int traceX, int traceY, int traceW, int traceH,
                int fallX, int fallY, int fallW, int fallH) {
  bool unchanged = (traceX == s_traceX && traceY == s_traceY && traceW == s_traceW &&
                    traceH == s_traceH && fallX == s_fallX && fallY == s_fallY &&
                    fallW == s_fallW && fallH == s_fallH);
  if (unchanged) return;          /* 布局没变就不重画, 免得纹理被清掉 */
  const bool reTrace = (traceW != s_traceW || traceH != s_traceH);
  const bool reFall  = (fallW  != s_fallW  || fallH != s_fallH);
  s_traceX = traceX; s_traceY = traceY; s_traceW = traceW; s_traceH = traceH;
  s_fallX = fallX; s_fallY = fallY; s_fallW = fallW; s_fallH = fallH;
  alloc_buffers(reTrace, reFall);
  invalidate();
}

void set_playing(bool playing) {
  s_playing = playing;
}

void set_level(uint8_t level) {
  s_level = level;
}

void invalidate() {
  clear_trace();
  clear_waterfall();
}

void tick(uint32_t now) {
  if (!g_gfx || !s_ready) return;
  if (now - s_lastTrace >= kTracePeriodMs) {
    uint32_t dt = now - s_lastTrace;
    s_lastTrace = now;
    update_spectrum(dt);
    render_trace();
  }
  if (now - s_lastFall >= kFallPeriodMs) {
    uint32_t dt = now - s_lastFall;
    s_lastFall = now;
    update_waterfall(dt);
  }
}

void release() {
  if (s_trace) { heap_caps_free(s_trace); s_trace = nullptr; }
  if (s_fall)  { heap_caps_free(s_fall);  s_fall  = nullptr; }
  if (s_env)   { heap_caps_free(s_env);   s_env   = nullptr; }
  s_tgt = s_peak = s_noise = s_xs = s_ys = s_yp = s_ycol = s_ema = nullptr;
  s_barEma = nullptr;
  s_ready = false;
}

} // namespace uivis
