#include "gps_receiver.h"
#include "log.h"
#include <Arduino.h>
#include <string.h>

namespace gps {
namespace {
constexpr uint32_t freshMs = 15000, lookupMs = 5000;
constexpr int rxPin = 21;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Reading published;

bool digit(char c) { return c >= '0' && c <= '9'; }
int hexDigit(char c) {
  if (digit(c)) return c-'0';
  if (c >= 'A' && c <= 'F') return c-'A'+10;
  if (c >= 'a' && c <= 'f') return c-'a'+10;
  return -1;
}

bool coordinate(const char* s, const char* hemisphere, bool latitude, float& out) {
  const int degrees = latitude ? 2 : 3;
  if (!hemisphere[0] || hemisphere[1]) return false;
  const bool negative = hemisphere[0] == (latitude ? 'S' : 'W');
  if (!negative && hemisphere[0] != (latitude ? 'N' : 'E')) return false;
  int d = 0;
  for (int i=0; i<degrees; ++i) {
    if (!digit(*s)) return false;
    d = 10*d + *s++ - '0';
  }
  if (!digit(s[0]) || !digit(s[1])) return false;
  double minutes = 10*(s[0]-'0') + s[1]-'0';
  s += 2;
  if (*s) {
    if (*s++ != '.' || !digit(*s)) return false;
    double place = 0.1;
    while (digit(*s)) { minutes += (*s++ - '0') * place; place *= 0.1; }
  }
  const int limit = latitude ? 90 : 180;
  if (*s || minutes >= 60 || d>limit || (d==limit && minutes>0)) return false;
  out = (negative ? -1 : 1) * (d + minutes/60);
  return true;
}

struct Receiver {
  char line[112]{};
  unsigned used = 0, frames = 0, bad = 0;
  bool collecting = false, fixed = false, stale = false;
  float lat = 0, lon = 0;
  uint32_t fixTime = 0, satTime = 0;
  int satellites = -1;
  Reading sample;

  void parse(uint32_t now) {
    char* star = strchr(line,'*');
    if (!star || strlen(star+1)!=2) { ++bad; return; }
    uint8_t sum = 0;
    for (char* p=line; p!=star; ++p) sum ^= *p;
    if (hexDigit(star[1])!=(sum>>4) || hexDigit(star[2])!=(sum&15)) { ++bad; return; }
    *star = 0;
    char* f[16] = {line};
    int n = 1;
    for (char* p=line; *p && n<16; ++p) {
      if (*p==',') { *p=0; f[n++]=p+1; }
    }
    if (strlen(f[0])!=5) return;
    const bool gga = !strcmp(f[0]+2,"GGA");
    if (!gga && strcmp(f[0]+2,"RMC")) return;
    if (n < (gga ? 8 : 7)) { ++bad; return; }
    if (gga) {
      if (strlen(f[6])!=1 || !digit(*f[6]) || strlen(f[7])>2) { ++bad; return; }
      int count = 0;
      for (char* c=f[7]; *c; ++c) {
        if (!digit(*c)) { ++bad; return; }
        count = count*10 + *c-'0';
      }
      satellites = *f[7] ? count : -1;
      satTime = now;
    }
    ++frames;
    // Only accept measured fixes, excluding simulated and dead-reckoned positions.
    const bool ok = gga ? (strchr("12345",*f[6]) && satellites!=0) :
      (!strcmp(f[2],"A") && (n<=12 || !*f[12] || (strlen(f[12])==1 && strchr("ADFRP",*f[12]))));
    if (!ok) { fixed = stale = false; sample = {}; return; }
    const int i = gga ? 2 : 3;
    float a, b;
    if (!coordinate(f[i],f[i+1],true,a) || !coordinate(f[i+2],f[i+3],false,b)) { ++bad; return; }
    lat = a; lon = b; fixTime = now; fixed = true; stale = false;
  }
  void feed(char c, uint32_t now) {
    if (c=='$') { collecting=true; used=0; return; }
    if (!collecting) return;
    if (c=='\r' || c=='\n') {
      collecting=false; line[used]=0; parse(now);
    } else if (c<32 || c>126 || used>=sizeof(line)-1) {
      collecting=false; ++bad;
    } else line[used++]=c;
  }
  Reading poll(uint32_t now) {
    if (fixed && now-fixTime>=freshMs) { fixed=false; stale=true; sample={}; }
    if (now-satTime>=freshMs) satellites=-1;
    if (!fixed) {
      sample.state = stale ? State::Stale : frames ? State::NoFix : State::NoData;
    } else if (!sample.nearest || fixTime-sample.sampleMs>=lookupMs || now-sample.sampleMs>=freshMs) {
      sample.lat=lat; sample.lon=lon; sample.sampleMs=fixTime;
      sample.nearest=airport_db::nearest(lat,lon,sample.km);
      sample.state=sample.nearest ? State::Fixed : State::NoFix;
    }
    sample.satellites=satellites;
    return sample;
  }
};

bool selfTest() {
  // Synthetic frames stay inside this local parser. Never publish them or write NVS.
  Receiver test;
  auto send = [&](const char* p, uint32_t ms) {
    while (*p) test.feed(*p++,ms);
    test.feed('\n',ms);
    return test.poll(ms);
  };
  const auto* sjw = airport_db::find("ZBSJ");
  const auto* pek = airport_db::find("PEK");
  if (!sjw || !pek || test.poll(0).state!=State::NoData) return false;
  send("$GNRMC,123520,V,,,,,,,271226,,,N*00",10);
  send("$GPGGA,123520,3861.000,N,11441.796,E,1,08,0.9,,,,,,*71",20);
  if (test.bad!=2 || test.fixed) return false;
  auto a=send("$GNGGA,123519,3816.842,N,11441.796,E,1,08,0.9,545.4,M,46.9,M,,*50",100);
  Follow follow;
  if (a.nearest!=sjw || a.km>0.01f || a.satellites!=8 || !follow.ready(a,pek)) return false;
  if (test.poll(15099).nearest!=sjw || test.poll(15100).state!=State::Stale) return false;
  auto b=send("$GPRMC,123519,A,4004.641,N,11635.802,E,0,0,271226,,,A*76",16000);
  if (b.nearest!=pek || follow.ready(b,sjw) || follow.ready(b,sjw)) return false;
  b.sampleMs+=lookupMs;
  if (!follow.ready(b,sjw)) return false;
  float south, west;
  return send("$GNRMC,123520,V,,,,,,,271226,,,N*48",22000).state==State::NoFix &&
         coordinate("3450.00","S",true,south) && south<0 && coordinate("17930.00","W",false,west) && west==-179.5f;
}

void worker(void*) {
  Receiver input;
  uint32_t lastLog=0;
  State prev=State::Unavailable;
  for (;;) {
    for (int i=0; i<256 && Serial1.available(); ++i) {
      const int c=Serial1.read();
      if (c>=0) input.feed((char)c,millis());
    }
    const auto reading=input.poll(millis());
    portENTER_CRITICAL(&lock);
    published=reading;
    portEXIT_CRITICAL(&lock);
    if (reading.state!=prev || millis()-lastLog>=15000) {
      prev=reading.state; lastLog=millis();
      LOG_PRINTF("[GPS] state=%s frames=%u bad=%u sats=%d nearest=%s stack=%u\n",
        prev==State::Fixed ? "fix" : prev==State::Stale ? "stale" : prev==State::NoData ? "no_data" : "no_fix",
        input.frames,input.bad,reading.satellites,reading.nearest ? reading.nearest->code() : "--",
        (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    }
    vTaskDelay(pdMS_TO_TICKS(25));
  }
}
} // namespace

void begin() {
  const bool passed=selfTest();
  LOG_PRINTF("[GPS] isolated GGA/RMC checksum coordinates expiry SJW/PEK hysteresis=%s\n",passed ? "PASS" : "FAIL");
  if (!passed) return;
  Serial1.setRxBufferSize(1024);
  Serial1.begin(9600,SERIAL_8N1,rxPin,-1);
  if (!Serial1 || xTaskCreate(worker,"gps",4096,nullptr,1,nullptr)!=pdPASS) {
    LOG_PRINTLN("[GPS] UART or task unavailable");
    Serial1.end();
    return;
  }
  LOG_PRINTF("[GPS] UART1 RX=GPIO%d 9600 8N1 TTL=15s\n",rxPin);
}
Reading read() {
  portENTER_CRITICAL(&lock);
  Reading r=published;
  portEXIT_CRITICAL(&lock);
  if (r.state==State::Fixed && millis()-r.sampleMs>=freshMs) { r={}; r.state=State::Stale; }
  return r;
}

bool Follow::ready(const Reading& r, const airport_db::Airport* current) {
  if (r.state!=State::Fixed || !r.nearest) { pending=nullptr; return false; }
  if (initial || !current) { initial=false; return current!=r.nearest; }
  if (current==r.nearest || airport_db::distanceKm(r.lat,r.lon,*current)<r.km+1.0f) {
    pending=nullptr;
    return false;
  }
  if (pending!=r.nearest || r.sampleMs-pendingMs>=freshMs) {
    pending=r.nearest; pendingMs=r.sampleMs;
    return false;
  }
  return r.sampleMs-pendingMs>=lookupMs;
}
} // namespace gps
