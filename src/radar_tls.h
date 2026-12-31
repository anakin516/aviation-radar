#pragma once
#include <WiFiClientSecure.h>
#include "log.h"

// One instance of Endpoint per worker. Reuse only an address that completed
// certificate-verified TLS for the same host. Never cache failed lookups.
struct Endpoint {
  IPAddress ip;
  uint32_t verifiedAt = 0;
  char name[64]{};
};
class RadarTLS : public WiFiClientSecure {
  Endpoint& endpoint;
  const char* stage = "http";
 public:
  explicit RadarTLS(Endpoint& state) : endpoint(state) {}
  const char* failure() const { return stage; }
  using WiFiClientSecure::connect;
  int connect(const char* host, uint16_t port, int32_t timeout) override {
    if (port != 443) return 0;
    const uint32_t start = millis();
    IPAddress ip;
    const bool resolved = Network.hostByName(host,ip)==1 && ip!=IPAddress(0,0,0,0);
    const uint32_t dnsMs = millis()-start;
    if (!resolved) {
      if (!endpoint.verifiedAt || strcmp(endpoint.name,host) ||
          millis()-endpoint.verifiedAt > 3600000UL) {
        stage = "dns";
        LOG_PRINTF("[NET] host=%s stage=dns failed ms=%lu\n",host,(unsigned long)dnsMs);
        return 0;
      }
      ip = endpoint.ip;
    }
    // Split the framework connect call for timing only. No application data
    // may be sent until startTLS verifies the server and the host name.
    _timeout = timeout;
    setPlainStart();
    if (!WiFiClientSecure::connect(ip,port,host,nullptr,nullptr,nullptr)) {
      stage = "tcp";
      char reason[80]{};
      const int err = lastError(reason,sizeof(reason));
      LOG_PRINTF("[NET] host=%s stage=tcp_setup dns_ms=%lu err=%d elapsed=%lu\n",
                 host,(unsigned long)dnsMs,err,(unsigned long)(millis()-start));
      return 0;
    }
    const uint32_t handshake = millis();
    const bool ok = startTLS()==1 && !stillInPlainStart();
    LOG_PRINTF("[NET] host=%s dns=%s dns_ms=%lu tcp_ms=%lu tls_ms=%lu verified=%d\n",
               host,resolved?"ok":"cached",(unsigned long)dnsMs,
               (unsigned long)(handshake-start-dnsMs),(unsigned long)(millis()-handshake),ok);
    if (!ok) { stop(); stage = "tls"; return 0; }
    if (resolved) {
      endpoint.ip = ip;
      endpoint.verifiedAt = millis();
      strlcpy(endpoint.name,host,sizeof(endpoint.name));
    }
    stage = "http";
    return 1;
  }
};
