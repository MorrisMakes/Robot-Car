// Reads the text messages of a u-blox NEO-6M. No Arduino code, so it is tested on the PC too.
#pragma once
#include <string.h>
#include "hardware.h"

namespace rover {

// Feed it every character from the GPS. It uses only the RMC message.
class RmcReader {
 public:
  bool sawMessage = false;     // the GPS is talking, with or without a position
  // True when a NEW position with a real satellite fix has arrived.
  bool feed(char c, LatLon& out) {
    if (c == '$') { n_ = 0; sawMessage = false; return false; }
    if (c == '\r' || c == '\n') {
      const bool ok = n_ > 0 && parse(out);
      n_ = 0;
      return ok;
    }
    if (n_ < (int)sizeof(line_) - 1) line_[n_++] = c; else n_ = 0;
    return false;
  }

 private:
  static int hex(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

  // "5607.1234" = 56 degrees and 7.1234 minutes. Returns false on anything odd.
  static bool parseDegrees(const char* s, double limit, double& out) {
    double v = 0, unit = 1;
    int digits = 0;
    bool point = false;
    for (; *s; s++) {
      if (*s == '.' && !point) { point = true; continue; }
      if (*s < '0' || *s > '9') return false;
      if (point) v += (*s - '0') * (unit /= 10); else { v = v * 10 + (*s - '0'); digits++; }
    }
    if (digits < 3 || !point) return false;
    const double whole = floor(v / 100), minutes = v - whole * 100;
    out = whole + minutes / 60;
    return minutes < 60 && out <= limit;
  }

  bool parse(LatLon& out) {
    line_[n_] = 0;
    char* star = strchr(line_, '*');
    if (!star || strlen(star) != 3) return false;
    int sum = 0;
    for (char* p = line_; p < star; p++) sum ^= *p;
    if (hex(star[1]) < 0 || hex(star[2]) < 0 || sum != hex(star[1]) * 16 + hex(star[2])) return false;
    *star = 0;

    // xxRMC, time, status, lat, N/S, lon, E/W, speed, course, date, variation, E/W, mode
    char* f[13] = {};
    int count = 0;
    for (char* p = line_; p && count < 13;) {
      f[count++] = p;
      p = strchr(p, ',');
      if (p) *p++ = 0;
    }
    if (strlen(f[0]) != 5 || strcmp(f[0] + 2, "RMC") != 0) return false;
    sawMessage = true;
    // Mode A = satellites, D = satellites with corrections. E is only an estimate, N is nothing.
    if (count < 13 || strcmp(f[2], "A") != 0 || (f[12][0] != 'A' && f[12][0] != 'D')) return false;
    // The same clock time twice means a frozen GPS, not a new position.
    if (!f[1][0] || strlen(f[1]) >= sizeof(lastTime_) || strcmp(f[1], lastTime_) == 0) return false;
    LatLon p;
    if (!parseDegrees(f[3], 90, p.lat) || !parseDegrees(f[5], 180, p.lon)) return false;
    if (*f[4] == 'S') p.lat = -p.lat; else if (*f[4] != 'N') return false;
    if (*f[6] == 'W') p.lon = -p.lon; else if (*f[6] != 'E') return false;
    strcpy(lastTime_, f[1]);
    out = p;
    return true;
  }

  char line_[100];
  int n_ = 0;
  char lastTime_[16] = "";
};

// Builds a u-blox setting message in buf (needs length + 8 bytes). Returns the total size.
inline int ubxMessage(uint8_t* buf, uint8_t cls, uint8_t id, const uint8_t* data, uint8_t length) {
  buf[0] = 0xB5; buf[1] = 0x62; buf[2] = cls; buf[3] = id; buf[4] = length; buf[5] = 0;
  memcpy(buf + 6, data, length);
  uint8_t a = 0, b = 0;
  for (int i = 2; i < length + 6; i++) { a += buf[i]; b += a; }
  buf[length + 6] = a;
  buf[length + 7] = b;
  return length + 8;
}

// 5 positions a second, and only the RMC message, so it fits in 9600 baud.
template <class Send>
void sendNeo6mSettings(Send send) {
  uint8_t buf[16];
  for (uint8_t message : {0, 1, 2, 3, 5}) {        // GGA, GLL, GSA, GSV, VTG off
    const uint8_t off[] = {0xF0, message, 0};
    send(buf, ubxMessage(buf, 0x06, 0x01, off, sizeof off));
  }
  const uint8_t rate[] = {200, 0, 1, 0, 1, 0};     // every 200 ms
  send(buf, ubxMessage(buf, 0x06, 0x08, rate, sizeof rate));
}

}  // namespace rover
