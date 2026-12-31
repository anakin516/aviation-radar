#include "aircraft_photo.h"
#include <ArduinoJson.h>
#include <memory>
#include <atomic>
#include <algorithm>
#include <esp_random.h>
#include <esp_heap_caps.h>
#include "log.h"
#include <SD_MMC.h>
#include <esp_rom_crc.h>
#include <time.h>

namespace aircraft_photo {
namespace {
constexpr uint32_t POS_TTL = 60 * 60 * 1000, NEG_TTL = 10 * 60 * 1000;
constexpr size_t CAP = 49152;
// A passive clock sample from the UI. No calls to the fetcher, DNS or Wi-Fi.
std::atomic<uint32_t> snapshotSeconds{0};
struct Entry {
  char reg[16]{};
  Info info;
  uint32_t until = 0;
  std::unique_ptr<LGFX_Sprite> image;
};
Entry cache[4];
SemaphoreHandle_t guard;
char wanted[16]{};
uint32_t requestedAt, nextAllowed;
int cursor;
Entry* find(const char* reg) {
  for (auto& item : cache) if (item.reg[0] && !strcmp(item.reg, reg) &&
      (int32_t)(item.until - millis()) > 0) return &item;
  return nullptr;
}
// The PC alone handles HTTPS. Accept bounded data over USB from the local helper.
struct Body {
  uint8_t* data = (uint8_t*)heap_caps_malloc(CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  size_t used = 0;
  ~Body() { heap_caps_free(data); }
};
bool helperAbsent = false;
bool readBlock(uint8_t* out, size_t count, uint32_t timeout) {
  uint32_t start = millis();
  for (size_t i=0;i<count;) {
    if (millis()-start > timeout) return false;
    int c = Serial.read();
    if (c < 0) { vTaskDelay(pdMS_TO_TICKS(2)); continue; }
    out[i++] = (uint8_t)c;
  }
  return true;
}
bool usbBody(const String& url, Body& body) {
  helperAbsent = true;
  if (!body.data || !Serial || url.length()>900) return false;
  const uint32_t nonce = esp_random();
  Serial.printf("\n[WM-USB] %08lx %s\n",(unsigned long)nonce,url.c_str());
  uint32_t reply[2]{};
  if (!readBlock((uint8_t*)reply,4,1200) || reply[0]!=nonce) return false;
  helperAbsent = false;
  if (!readBlock((uint8_t*)reply,8,11000) || !reply[0] || reply[0]>CAP) return false;
  const uint32_t start=millis();
  body.used=0;
  while (body.used<reply[0]) {
    if(millis()-start>8500) return false;
    const size_t n=std::min((size_t)128,(size_t)reply[0]-body.used);
    Serial.printf("\n[WM-READ] %u\n",(unsigned)body.used);
    if (!readBlock(body.data+body.used,n,800)) return false;
    body.used+=n;
  }
  if (esp_rom_crc32_le(0,body.data,body.used)!=reply[1]) return false;
  LOG_PRINTF("[PHOTO] USB Commons bytes=%u\n",(unsigned)body.used);
  return true;
}
bool credit(const char* text, char* dst, size_t length) {
  // A single plain name or Wikimedia user link. Reject partial or unrenderable credits.
  String a(text);
  a.trim();
  if (a.startsWith("<a ") && a.endsWith("</a>") && a.indexOf('>') > 0)
    a = a.substring(a.indexOf('>') + 1, a.length() - 4);
  a.trim();
  if (!a.length() || a.length() >= length || a.length() > 16) return false;
  for (char c : a) if (c < 32 || c > 126 || c == '<' || c == '>' || c == '&') return false;
  strlcpy(dst, a.c_str(), length);
  return true;
}

String metadata(Entry& job) {
  Body body;
  const String url = String("https://commons.wikimedia.org/w/api.php?action=query&format=json&formatversion=2"
    "&generator=categorymembers&gcmtitle=Category:") + job.reg + "%20(aircraft)&gcmtype=file&gcmlimit=4"
    "&prop=imageinfo&iiprop=url%7Cextmetadata%7Cmime&iiextmetadatafilter=Artist%7CLicenseShortName%7CLicenseUrl%7CRestrictions&iiurlwidth=250";
  if (!usbBody(url, body)) return {};
  JsonDocument doc;
  if (deserializeJson(doc, (char*)body.data, body.used)) return {};
  const JsonArrayConst pages = doc["query"]["pages"].as<JsonArrayConst>();
  for (JsonObjectConst page : pages) {
    const JsonObjectConst info = page["imageinfo"][0];
    const JsonObjectConst ex = info["extmetadata"];
    const String license = ex["LicenseShortName"]["value"] | "";
    String licenseUrl = ex["LicenseUrl"]["value"] | "";
    if (licenseUrl.endsWith("/")) licenseUrl.remove(licenseUrl.length()-1);
    const String restriction = ex["Restrictions"]["value"] | "";
    const String thumb = info["thumburl"] | "";
    if (restriction.length() || !(info["mime"] == "image/jpeg") ||
        (!thumb.startsWith("https://thumb.wikimedia.org/wikipedia/commons/thumb/") &&
         !thumb.startsWith("https://upload.wikimedia.org/wikipedia/commons/thumb/")) ||
        thumb.length() > 850 || thumb.indexOf('\r') >= 0 || thumb.indexOf('\n') >= 0 ||
        !((license == "CC BY 4.0" && licenseUrl == "https://creativecommons.org/licenses/by/4.0") ||
          (license == "CC BY-SA 4.0" && licenseUrl == "https://creativecommons.org/licenses/by-sa/4.0"))) continue;
    if (!credit(ex["Artist"]["value"] | "", job.info.artist, sizeof(job.info.artist))) continue;
    job.info.pageId = page["pageid"] | 0u;
    if (!job.info.pageId) continue;
    strlcpy(job.info.license, license.c_str(), sizeof(job.info.license));
    return thumb;
  }
  return {};
}

// Accept only baseline RGB/YCbCr JPEG thumbnails. Validate dimensions before decoding.
bool dimensions(const uint8_t* p, size_t n, int& w, int& h) {
  if (n < 12 || p[0] != 255 || p[1] != 216 || p[n-2] != 255 || p[n-1] != 217) return false;
  for (size_t i = 2; i + 10 < n; ) {
    if (p[i++] != 255) return false;
    const uint8_t marker = p[i++];
    const size_t size = (p[i] << 8) + p[i+1];
    if (size < 2 || i + size > n) return false;
    if (marker == 0xc0 && size == 17 && p[i+2] == 8 && p[i+7] == 3) {
      w = (p[i+5] << 8) + p[i+6];
      h = (p[i+3] << 8) + p[i+4];
      return w >= 80 && w <= 250 && h >= 48 && h <= 185;
    }
    if (marker == 0xda || (marker >= 0xc1 && marker <= 0xcf && marker != 0xc4)) return false;
    i += size;
  }
  return false;
}

bool decode(Body& body, Entry& job) {
  int w, h;
  if (!dimensions(body.data, body.used, w, h)) return false;
  job.image.reset(new (std::nothrow) LGFX_Sprite());
  if (!job.image) return false;
  job.image->setPsram(true);
  return job.image->createSprite(w, h) && job.image->drawJpg(body.data, body.used, 0, 0, w, h);
}

// Single writer: the photo task owns both cache tiers and every filesystem call.
// Fixed hash slots cap the cache without directory scans or user-file eviction.
constexpr int SLOTS = 64;
constexpr char DIR[] = "/RADAR-PHOTO";
struct DiskHeader {
  uint32_t magic, length, page, saved;
  char reg[16], artist[32], license[16];
  uint32_t crc;
};
static_assert(sizeof(DiskHeader) == 84, "photo file format");
bool mounted = false, mountTried = false;
struct Blob {
  uint8_t* bytes = nullptr;
  size_t size = 0;
  uint32_t saved = 0;
};
Blob ram[24];
uint32_t hashReg(const char* reg) {
  return esp_rom_crc32_le(0,(const uint8_t*)reg,strlen(reg));
}
uint32_t checksum(const DiskHeader& h, const Body& body) {
  const uint32_t crc = esp_rom_crc32_le(0,(const uint8_t*)&h,offsetof(DiskHeader,crc));
  return esp_rom_crc32_le(crc,body.data,body.used);
}
uint32_t epoch() {
  // adsb.fi v3 returns epoch milliseconds. No extra clock or network service.
  if (const uint32_t t = snapshotSeconds.load()) return t;
  const time_t utc = time(nullptr);
  return utc > 1600000000 ? (uint32_t)utc : 0;
}
void mountCard() {
  if (mountTried) return;
  mountTried = true;
  // LCDWIKI ES3C40P 1-bit SDMMC: CLK 38, CMD 40, D0 39. Never format.
  mounted = SD_MMC.setPins(38,40,39) && SD_MMC.begin("/sdcard",true,false,10000,3) &&
            (SD_MMC.exists(DIR) || SD_MMC.mkdir(DIR));
  LOG_PRINTF("[PHOTO] TF=%d compressed_slots=%u\n",mounted,(unsigned)(sizeof(ram)/sizeof(ram[0])));
}
void filename(char* out,size_t cap,const char* reg) {
  snprintf(out,cap,"%s/C%02u.WM1",DIR,(unsigned)(hashReg(reg)%SLOTS));
}
void save(Entry& job, const Body& body) {
  DiskHeader h{};
  h.magic = 0x314d5750;
  h.length = body.used;
  h.page = job.info.pageId;
  h.saved = epoch();
  strlcpy(h.reg,job.reg,sizeof(h.reg));
  strlcpy(h.artist,job.info.artist,sizeof(h.artist));
  strlcpy(h.license,job.info.license,sizeof(h.license));
  h.crc = checksum(h,body);
  auto& slot = ram[hashReg(job.reg)%24];
  auto* fresh = (uint8_t*)heap_caps_malloc(sizeof(h)+body.used,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
  if (fresh) {
    memcpy(fresh,&h,sizeof(h));
    memcpy(fresh+sizeof(h),body.data,body.used);
    heap_caps_free(slot.bytes);
    slot = {fresh,body.used,millis()};
  }
  if (!mounted || !h.saved) return;
  char path[48]; filename(path,sizeof(path),job.reg);
  constexpr char tmp[] = "/RADAR-PHOTO/new.tmp";
  File f = SD_MMC.open(tmp,FILE_WRITE);
  bool ok = f && f.write((const uint8_t*)&h,sizeof(h)) == sizeof(h) && f.write(body.data,body.used)==body.used;
  f.close();
  if (ok) {
    if (SD_MMC.exists(path)) SD_MMC.remove(path);
    ok = SD_MMC.rename(tmp,path);
  }
  if (!ok) SD_MMC.remove(tmp);
  LOG_PRINTF("[PHOTO] TF_write=%d bytes=%u\n",ok,(unsigned)body.used);
}
bool load(Entry& job, bool diskOnly=false) {
  mountCard();
  DiskHeader h{};
  Body body;
  if (!body.data) return false;
  auto& slot = ram[hashReg(job.reg)%24];
  bool mem = !diskOnly && slot.bytes && millis()-slot.saved < 86400000 &&
             !strncmp(((const DiskHeader*)slot.bytes)->reg,job.reg,sizeof(h.reg));
  if (mem) {
    memcpy(&h,slot.bytes,sizeof(h));
    body.used = slot.size;
    memcpy(body.data,slot.bytes+sizeof(h),body.used);
  } else {
    if (!mounted) return false;
    char path[48]; filename(path,sizeof(path),job.reg);
    if (!SD_MMC.exists(path)) return false;
    File f = SD_MMC.open(path,FILE_READ);
    if (!f || f.read((uint8_t*)&h,sizeof(h))!=sizeof(h) || h.length>CAP ||
        f.size()!=sizeof(h)+h.length || f.read(body.data,h.length)!=h.length) return false;
    body.used=h.length;
    const uint32_t now=epoch();
    if (!h.saved || !now || now<h.saved || now-h.saved>7*86400) return false;
  }
  if (h.magic!=0x314d5750 || !h.page || h.length!=body.used || checksum(h,body)!=h.crc ||
      strncmp(h.reg,job.reg,sizeof(h.reg)) || h.artist[31] || h.license[15] ||
      (strcmp(h.license,"CC BY 4.0") && strcmp(h.license,"CC BY-SA 4.0")) ||
      !credit(h.artist,job.info.artist,sizeof(job.info.artist)) || !decode(body,job)) return false;
  strlcpy(job.info.license,h.license,sizeof(job.info.license));
  job.info.pageId=h.page;
  LOG_PRINTF("[PHOTO] cache=%s reg=%s page=%lu\n",mem?"psram":"TF",job.reg,(unsigned long)h.page);
  return true;
}
} // namespace

static TaskHandle_t worker;
static bool service();
static void photoTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
    service();
  }
}
void noteTime(uint64_t ms) {
  if (ms >= 1600000000000ULL && ms < 4102444800000ULL) snapshotSeconds.store(ms/1000);
}
void begin() {
  LOG_PRINTLN("[PHOTO] local only: PSRAM, TF, USB; network disabled");

  if (!guard) guard = xSemaphoreCreateMutex();
  if (guard && !worker && xTaskCreatePinnedToCore(photoTask, "aircraft_photo", 16384,
      nullptr, 1, &worker, 0) != pdPASS) {
    worker = nullptr;
    LOG_PRINTLN("[PHOTO] worker unavailable");
  }
}
void cancel() {
  if (!guard) return;
  xSemaphoreTake(guard, portMAX_DELAY);
  wanted[0] = 0;
  xSemaphoreGive(guard);
}
void request(const char* reg) {
  cancel();
  if (!guard || !worker || !reg || strlen(reg) < 3 || strlen(reg) >= sizeof(wanted)) return;
  for (const char* p = reg; *p; ++p)
    if (!((*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') || *p == '-')) return;
  xSemaphoreTake(guard, portMAX_DELAY);
  if (!find(reg)) {
    strlcpy(wanted, reg, sizeof(wanted));
    requestedAt = millis();
    xTaskNotifyGive(worker);
  }
  xSemaphoreGive(guard);
}

static bool service() {
  static Entry job;
  static String thumb;
  if (!guard) return false;
  xSemaphoreTake(guard, portMAX_DELAY);
  if (wanted[0] && millis() - requestedAt > 45000) {
    LOG_PRINTF("[PHOTO] expired reg=%s\n",wanted);
    wanted[0] = 0;
  }
  if (strcmp(wanted, job.reg)) { thumb = ""; job.reg[0] = 0; }
  if (!wanted[0]) {
    xSemaphoreGive(guard);
    return false;
  }
  const bool fresh = strcmp(job.reg,wanted)!=0;
  if (fresh) {
    job = Entry{};
    strlcpy(job.reg,wanted,sizeof(job.reg));
  }
  xSemaphoreGive(guard);
  bool ok = fresh && load(job);
  if (!ok) {
    if ((int32_t)(millis()-nextAllowed)<0) return false;
    nextAllowed = millis()+7000;
    if (!thumb.length()) {
      thumb = metadata(job);
      if (thumb.length()) { nextAllowed=millis()+7000; return true; }
    } else {
      Body bytes;
      ok = usbBody(thumb,bytes) && decode(bytes,job);
      if (ok) {
        save(job,bytes);
        LOG_PRINTF("[PHOTO] JPEG %ux%u\n",job.image->width(),job.image->height());
        if (!strcmp(job.reg,"B-3167")) {
          Entry copy;
          strlcpy(copy.reg,job.reg,sizeof(copy.reg));
          const bool psram=load(copy) && copy.info.pageId==job.info.pageId;
          const bool disk=mounted && load(copy,true) && copy.info.pageId==job.info.pageId;
          LOG_PRINTF("[PHOTO] readback ram=%d disk=%d\n",psram,disk);
        }
      }
      thumb = "";
    }
  }
  if (!ok) { job.image.reset(); job.info = {}; }
  job.until = millis() + (ok ? POS_TTL : (helperAbsent ? 15000u : NEG_TTL));
  LOG_PRINTF("[PHOTO] reg=%s page=%lu decoded=%d stack=%u\n", job.reg,
             (unsigned long)job.info.pageId, ok, (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  xSemaphoreTake(guard, portMAX_DELAY);
  if (!strcmp(wanted, job.reg)) wanted[0] = 0;
  cache[cursor] = std::move(job);
  job = Entry{};
  cursor = (cursor + 1) % 4;
  xSemaphoreGive(guard);
  return true;
}
Info status(const char* reg) {
  Info info;
  if (!guard) return info;
  xSemaphoreTake(guard, portMAX_DELAY);
  Entry* e = find(reg);
  if (e) info = e->info;
  else info.pending = wanted[0] && !strcmp(reg, wanted) && millis() - requestedAt < 45000;
  xSemaphoreGive(guard);
  return info;
}
bool paint(LovyanGFX& dst, const char* reg, uint32_t pageId, int x, int y) {
  if (!guard || !pageId) return false;
  xSemaphoreTake(guard, portMAX_DELAY);
  Entry* e = find(reg);
  const bool ok = e && e->image && e->info.pageId == pageId;
  if (ok) e->image->pushSprite(&dst, x + (250-e->image->width())/2, y + (185-e->image->height())/2);
  xSemaphoreGive(guard);
  return ok;
}
} // namespace aircraft_photo
