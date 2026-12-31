#pragma once

#include <Arduino.h>

namespace wifi {
void begin();
bool connect_saved(uint32_t timeoutMs);
bool connect(const String& ssid, const String& pass, uint32_t timeoutMs);
void disconnect();
void start_ap();
void stop_ap();
bool ap_active();
String ap_ssid();
String ap_ip();
bool connected();
String local_ip();
int rssi();
String current_ssid();
int scan_start();
int scan_poll();
int scan_count();
String scan_ssid(int i);
int scan_rssi(int i);
bool scan_open(int i);
void loop();
void serve();
} // namespace wifi
