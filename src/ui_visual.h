#pragma once

#include <Arduino.h>
#include "board_lgfx.hpp"

/*
 * V1.0.21 主界面动态可视化 (真实音频频谱)
 * --------------------------------------------------------------
 *  - 频谱折线图: 直接用 audio_scope 的 512 点 FFT 结果 (100Hz~20kHz 对数频带),
 *    纵轴是音频幅度 (0 ~ -60 dBFS);
 *  - 瀑布: 同一份频谱数据滚成纹理, 是主界面的视觉重点;
 *  - 还没收到真实音频 (未播放) 时才退回装饰性随机动画, 屏幕不会空白;
 *  - 纹理缓冲放 PSRAM, 不占内部堆 (内部堆稳态只剩 ~96KB);
 *  - 帧率: 折线 ~12fps, 瀑布 ~6fps, 整块 pushImage, 不整屏刷新。
 *  - 颜色: 256 级 LUT 预计算 (信号强度 -> 颜色), 绘制时只查表不做逐像素插值;
 *    底噪截断/增益/Gamma 见 include/radio_config.h 的 SCOPE_DBMIN / SCOPE_DBMAX /
 *    SCOPE_GAMMA, 映射函数在 src/scope_map.h。
 */
namespace uivis {

void begin(LGFX* gfx);

/* 折线图区 + 瀑布区 (屏幕坐标); 尺寸变化时自动重建缓冲 */
void set_layout(int traceX, int traceY, int traceW, int traceH,
                int fallX, int fallY, int fallW, int fallH);

void set_playing(bool playing);

/* 真实音频电平 0..100, 只用来调幅 */
void set_level(uint8_t level);

/* 强制整块重画 */
void invalidate();

/* 推进动画 (主循环调用, 内部限帧) */
void tick(uint32_t now);

/* 释放 PSRAM 缓冲 */
void release();

} // namespace uivis
