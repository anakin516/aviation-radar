#include <Arduino.h>
#include <WiFi.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "battery.h"
#include "board_lgfx.hpp"
#include "board_pins.h"
#include "diag.h"
#include "fw_version.h"
#include "fw_menu.h"
#include "log.h"
#include "radio_config.h"
#include "radar.h"
#include "radar_data.h"
#include "route_lookup.h"
#include "aircraft_photo.h"
#include "store.h"
#include "ui_font.h"
#include "wifi_radio.h"

LGFX lcd;

static void drawStatus(const char* message) {
  lcd.fillScreen(0x0008);
  lcd.fillRoundRect(24, 78, 288, 108, 9, 0x0841);
  uifont::draw(lcd, 43, 101, "AVIATION RADAR", 0x07FF, 0x0841, uifont::FONT_TITLE);
  uifont::draw(lcd, 43, 146, message, 0xBDF7, 0x0841, uifont::FONT_BODY);
}

void setup() {
#if PIN_AUDIO_EN >= 0
  // FM8002E is active-low: mute it before serial, delays, or other startup work.
  pinMode(PIN_AUDIO_EN, OUTPUT);
  digitalWrite(PIN_AUDIO_EN, HIGH);
#endif

  Serial.begin(115200);
  Serial0.begin(115200);
  delay(250);

  diag::begin();
  /* TLS 握手 (P-256 软件 ECC) 在 core 0 上是连续 CPU 运算; 默认 5 秒的任务看门狗
     会把 IDLE0 短暂得不到调度误判成死锁。放宽到 20 秒, 仍保留真死机时 panic 复位。 */
  {
    esp_task_wdt_config_t wdt = {};
    wdt.timeout_ms = 20000;
    wdt.idle_core_mask = 1u << 0;
    wdt.trigger_panic = true;
    esp_err_t werr = esp_task_wdt_reconfigure(&wdt);
    if (werr != ESP_OK) werr = esp_task_wdt_init(&wdt);
    LOG_PRINTF("[WDT] task watchdog timeout=20000ms reconfigure=%d\n", (int)werr);
  }
  diag::set_step(diag::STEP_BOOT);
  store::begin();
  battery::begin();
  esp_ota_mark_app_valid_cancel_rollback();

  LOG_PRINTLN("==============================================");
  LOG_PRINTF(" %s V%s\n", FW_TITLE, FW_VERSION);
  LOG_PRINTF(" app slot: %s, reset reason: %d\n", fwmenu::current_slot(), (int)esp_reset_reason());
  LOG_PRINTLN(" Audio playback disabled; amplifier GPIO1 forced HIGH");
  LOG_PRINTLN("==============================================");

  lcd.begin();
  lcd.setBrightness((uint8_t)(store::brightness() * 255 / 100));
  drawStatus("正在启动 Wi-Fi...");

  wifi::begin();
  diag::set_step(diag::STEP_WIFI);
  const bool net = wifi::connect_saved(WIFI_CONNECT_TIMEOUT_MS);
  if (!net) {
    LOG_PRINTLN("[WIFI] saved network unavailable; starting setup AP and scan");
    wifi::start_ap();
    wifi::scan_start();
  } else {
    const IPAddress dns0 = WiFi.dnsIP(0);
    if (dns0 == IPAddress(0, 0, 0, 0)) {
      WiFi.setDNS(IPAddress(223, 5, 5, 5), IPAddress(119, 29, 29, 29));
      LOG_PRINTLN("[WIFI] DHCP provided no DNS; fallback DNS configured");
    }
    LOG_PRINTF("[WIFI] connected, RSSI=%d dBm\n", WiFi.RSSI());
  }

  radar::begin();
  radar_data::begin();
  route_lookup::begin();
  aircraft_photo::begin();
  LOG_PRINTLN("[APP] Aviation Radar UI ready; no radio catalogue or audio tasks started");
}

void loop() {
  wifi::loop();
  battery::loop();
  radar::loop();
  delay(5);
}
