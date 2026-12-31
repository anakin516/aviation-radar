#include "wifi_radio.h"

#include <WiFi.h>
#include <WebServer.h>

#include "log.h"
#include "radio_config.h"
#include "store.h"

namespace {

WebServer* g_server = nullptr;
String     g_apName;
bool       g_apRunning = false;
unsigned long g_lastReconnect = 0;

/* ---- Web 控制面板 (借鉴 jradio / MiniWebRadio / AtlasCube / MicroMkr) ---- */

struct ScanEntry { String ssid; int rssi; bool open; };
ScanEntry g_scan[WIFI_SCAN_MAX];
int       g_scanCount = 0;

String make_ap_name() {
  uint64_t mac = ESP.getEfuseMac();
  char suffix[5];
  snprintf(suffix, sizeof(suffix), "%04X", (uint16_t)(mac & 0xFFFF));
  return String(RADIO_AP_PREFIX) + "-" + suffix;
}

/* ---------------- Web 控制面板 ---------------- */

String page_head() {
  String h;
  h.reserve(4096);
  h += "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n";
  h += "Connection: close\r\n\r\n";
  h += "<!doctype html><html><head><meta charset=utf-8>";
  h += "<meta name=viewport content=\"width=device-width,initial-scale=1\">";
  h += "<title>Aviation Radar - Wi-Fi Setup</title><style>";
  h += "body{font-family:sans-serif;background:#101418;color:#e8eef5;margin:16px}";
  h += "h2{color:#4fd1ff}input,select,button{font-size:16px;padding:8px;margin:4px 0;width:100%}";
  h += "button{background:#1f6feb;color:#fff;border:0;border-radius:6px}";
  h += "li{list-style:none;padding:6px 0;border-bottom:1px solid #26303a}";
  h += "</style></head><body><h2>Aviation Radar - Wi-Fi Setup</h2>";
  return h;
}

String page_networks() {
  String h;
  h.reserve(3072);
  h += "<form method=POST action=/submit><select name=ssid>";
  for (int i = 0; i < g_scanCount; ++i) {
    h += "<option value=\"" + g_scan[i].ssid + "\">" + g_scan[i].ssid +
         " (" + String(g_scan[i].rssi) + "dBm" + (g_scan[i].open ? ", 开放" : "") + ")</option>";
  }
  h += "</select><input type=password name=pass placeholder=\"Wi-Fi 密码 (开放网络留空)\" autocomplete=off>";
  h += "<button type=submit>连接</button></form><p>当前已保存: ";
  String ssid, pass;
  store::load_wifi(ssid, pass);
  h += ssid.length() ? ssid : "(无)";
  h += "</p><ul>";
  for (int i = 0; i < g_scanCount; ++i) {
    h += "<li>" + g_scan[i].ssid + " &nbsp;" + String(g_scan[i].rssi) + "dBm</li>";
  }
  h += "</ul>";
  return h;
}

void handle_root() {
  String body = page_head() + page_networks() + "</body></html>";
  g_server->send(200, "text/html; charset=utf-8", body);
}

void handle_scan() {
  g_scanCount = 0;
  int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n && g_scanCount < WIFI_SCAN_MAX; ++i) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    g_scan[g_scanCount].ssid = s;
    g_scan[g_scanCount].rssi = WiFi.RSSI(i);
    g_scan[g_scanCount].open = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
    g_scanCount++;
  }
  WiFi.scanDelete();
  String body = page_head() + page_networks() + "</body></html>";
  g_server->send(200, "text/html; charset=utf-8", body);
}

void handle_submit() {
  String ssid = g_server->arg("ssid");
  String pass = g_server->arg("pass");
  if (ssid.length() == 0) {
    g_server->send(400, "text/html; charset=utf-8",
                   page_head() + "<p>缺少 SSID</p>" + page_networks() + "</body></html>");
    return;
  }
  store::save_wifi(ssid, pass);
  String body = page_head() + "<h2>已保存</h2><p>" + ssid +
                "</p><p>正在连接, 稍候设备会自动重启…</p></body></html>";
  g_server->send(200, "text/html; charset=utf-8", body);
  delay(300);
  ESP.restart();
}

} // namespace

namespace wifi {

void begin() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  /* 必须先初始化 WiFi / esp_netif (lwip tcpip 线程), 再起 WebServer:
     实测踩坑: 之前直接 g_server->begin() -> lwip_socket -> xQueueSemaphoreTake(NULL)
     触发 assert (tcpip mbox 队列还不存在), 收音机固件开机即复位循环。 */
  WiFi.mode(WIFI_AP_STA);
  if (g_server) {
    delete g_server;
    g_server = nullptr;
  }
  g_server = new WebServer(RADIO_WEB_PORT);
  g_server->on("/", HTTP_GET, handle_root);
  g_server->on("/wifi", HTTP_GET, handle_root);
  g_server->on("/scan", HTTP_GET, handle_scan);
  g_server->on("/submit", HTTP_POST, handle_submit);
  g_server->onNotFound(handle_root);
  g_server->begin();
  LOG_PRINTLN("[WIFI] init");
}

bool connect_saved(uint32_t timeoutMs) {
  String ssid, pass;
  if (!store::load_wifi(ssid, pass) || ssid.length() == 0) {
    LOG_PRINTLN("[WIFI] 无已保存凭据");
    return false;
  }
  return connect(ssid, pass, timeoutMs);
}

bool connect(const String& ssid, const String& pass, uint32_t timeoutMs) {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(RADIO_DEVICE_NAME);
  WiFi.begin(ssid.c_str(), pass.c_str());
  LOG_PRINTF("[WIFI] 连接 SSID: %s\n", ssid.c_str());

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    delay(250);
    log_puts(".");
  }
  log_puts("\n");

  if (WiFi.status() == WL_CONNECTED) {
    LOG_PRINTF("[WIFI] 已连接 IP=%s RSSI=%d\n",
               WiFi.localIP().toString().c_str(), WiFi.RSSI());
    /*
     * V1.0.46: 连接成功后再取网络栈任务优先级。
     *   V1.0.45 那行打在 [PCM] 初始化时刻, 此时 wifi / tcpip 任务还没创建,
     *   xTaskGetHandle 必然取不到, 只能打印 0 (板测已确认)。
     *   连接成功后的真实值才是有效的调度竞争指标。
     */
    {
      unsigned wifiPrio = 0, tcpipPrio = 0;
      const char* wifiName = "-";
      const char* tcpipName = "-";
#if defined(INCLUDE_xTaskGetHandle) && INCLUDE_xTaskGetHandle
      /*
       * V1.0.47: 任务名要按 IDF 实际值逐个试。
       *   lwIP 的 tcpip 线程默认名是 "tiT" (lwip core/tcpip.c), 有的端口改成 "tcpip_thread";
       *   WiFi 驱动任务名随 IDF 版本变 ("wifi_task" / "esp_wifi_task")。
       *   V1.0.46 只试了 "wifi_task"/"wifiTsk"/"tcpip_thread", 连接成功后仍全取不到。
       */
      static const char* kWifiNames[] = {"wifi_task", "esp_wifi_task", "wifiTsk"};
      for (size_t i = 0; i < sizeof(kWifiNames) / sizeof(kWifiNames[0]); i++) {
        TaskHandle_t wt = xTaskGetHandle(kWifiNames[i]);
        if (wt) { wifiPrio = (unsigned)uxTaskPriorityGet(wt); wifiName = kWifiNames[i]; break; }
      }
      static const char* kTcpipNames[] = {"tiT", "tcpip_thread"};
      for (size_t i = 0; i < sizeof(kTcpipNames) / sizeof(kTcpipNames[0]); i++) {
        TaskHandle_t tt = xTaskGetHandle(kTcpipNames[i]);
        if (tt) { tcpipPrio = (unsigned)uxTaskPriorityGet(tt); tcpipName = kTcpipNames[i]; break; }
      }
#endif
      LOG_PRINTF("[WIFI] 网络栈任务优先级 wifi=%u(%s) tcpip=%u(%s) 名称取不到记 0, 数值越大越会抢占音频\n",
                 wifiPrio, wifiName, tcpipPrio, tcpipName);
      /*
       * V1.0.47: 再枚举一次系统里优先级 >= 6 的任务 (只做一次, 首次连上 WiFi 时)。
       *   任务名 + 实际优先级, 用来定位"谁在抢占音频"。
       */
      static bool s_taskDumpDone = false;
      if (!s_taskDumpDone) {
        s_taskDumpDone = true;
        TaskStatus_t* st = (TaskStatus_t*)malloc(4096);
        if (st) {
          UBaseType_t n = uxTaskGetSystemState(st, (UBaseType_t)(4096 / sizeof(TaskStatus_t)), NULL);
          LOG_PRINTF("[TASK] 系统任务数=%u, 优先级>=6 的任务:\n", (unsigned)n);
          for (UBaseType_t i = 0; i < n; i++) {
            if (st[i].uxCurrentPriority < 6) continue;
            char nm[24];
            int k = 0;
            while (k < (int)configMAX_TASK_NAME_LEN - 1 && st[i].pcTaskName[k]) { nm[k] = st[i].pcTaskName[k]; k++; }
            nm[k] = 0;
            LOG_PRINTF("[TASK] %s 优先级=%u 状态=%u\n", nm,
                       (unsigned)st[i].uxCurrentPriority, (unsigned)st[i].eCurrentState);
          }
          free(st);
        } else {
          LOG_PRINTLN("[TASK] 枚举缓冲分配失败, 跳过");
        }
      }
    }
    if (g_apRunning) stop_ap();
    return true;
  }
  LOG_PRINTF("[WIFI] 连接失败 status=%d\n", (int)WiFi.status());
  return false;
}

void disconnect() {
  WiFi.disconnect(true, false);
}

void start_ap() {
  if (g_apRunning) return;
  g_apName = make_ap_name();
  String pwd = store::ap_password();
  WiFi.mode(WIFI_AP_STA);
  g_apRunning = WiFi.softAP(g_apName.c_str(), pwd.c_str());
  LOG_PRINTLN("========== Wi-Fi 配置热点 ==========");
  LOG_PRINTF("SSID     : %s\n", g_apName.c_str());
  LOG_PRINTF("密码     : %s\n", pwd.c_str());
  LOG_PRINTF("配网页面 : http://%s/\n", WiFi.softAPIP().toString().c_str());
  LOG_PRINTLN("=====================================");
}

void stop_ap() {
  if (!g_apRunning) return;
  WiFi.softAPdisconnect(true);
  g_apRunning = false;
  LOG_PRINTLN("[AP] 配置热点已关闭");
}

bool   ap_active()   { return g_apRunning; }
String ap_ssid()     { return g_apName; }
String ap_ip()       { return WiFi.softAPIP().toString(); }
bool   connected()   { return WiFi.status() == WL_CONNECTED; }
String local_ip()    { return WiFi.localIP().toString(); }
int    rssi()        { return WiFi.RSSI(); }
String current_ssid() { return WiFi.SSID(); }

int scan_start() {
  int st = WiFi.scanComplete();
  if (st == WIFI_SCAN_RUNNING) return -1;
  if (st >= 0 || st == WIFI_SCAN_FAILED) WiFi.scanDelete();
  g_scanCount = 0;
  return WiFi.scanNetworks(true, true);
}

int scan_poll() {
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return -1;
  if (n == WIFI_SCAN_FAILED) { g_scanCount = 0; return -2; }
  g_scanCount = 0;
  for (int i = 0; i < n && g_scanCount < WIFI_SCAN_MAX; ++i) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    g_scan[g_scanCount].ssid = s;
    g_scan[g_scanCount].rssi = WiFi.RSSI(i);
    g_scan[g_scanCount].open = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
    g_scanCount++;
  }
  WiFi.scanDelete();
  return g_scanCount;
}

int    scan_count()   { return g_scanCount; }
String scan_ssid(int i) { return (i >= 0 && i < g_scanCount) ? g_scan[i].ssid : ""; }
int    scan_rssi(int i) { return (i >= 0 && i < g_scanCount) ? g_scan[i].rssi : 0; }
bool   scan_open(int i) { return (i >= 0 && i < g_scanCount) ? g_scan[i].open : false; }

void serve() {
  if (g_server) g_server->handleClient();
}

void loop() {
  serve();
  if (connected()) return;
  if (millis() - g_lastReconnect < 15000) return;
  g_lastReconnect = millis();

  String ssid, pass;
  if (!store::load_wifi(ssid, pass) || ssid.length() == 0) return;
  if (g_apRunning) {
    if (connect(ssid, pass, WIFI_CONNECT_TIMEOUT_MS)) {
      stop_ap();
      LOG_PRINTLN("[WIFI] 已切换到已保存的网络");
    }
  } else {
    WiFi.reconnect();
  }
}

} // namespace wifi
