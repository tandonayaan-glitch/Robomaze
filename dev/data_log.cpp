#include "data_log.h"
#include "platform.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// Keep this much flash free for the filesystem itself, never give it to the log.
static const uint32_t RESERVE_BYTES   = 16384;
static const uint32_t FLUSH_EVERY_MS  = 1000;     // at most ~1 s of data can be lost on power loss
static const size_t   LOG_LINE_MAX        = 200;
static const size_t   CHUNK_BYTES     = 128;

static bool     enabled = false;
static bool     fullReported = false;
static uint32_t budget = 0;            // bytes the log may still write (host: effectively unlimited)
static uint32_t written = 0;           // bytes written this run
static uint32_t lastFlushMs = 0;
static void (*lineHook)(const char*) = 0;

// ============================================================ storage backends
#if defined(HOST_BUILD)
// ---------------------------------------------------------------- PC build
static const char* PATH = "robot_log.txt";
static const bool  TRUNCATE_ON_BOOT = true;     // every PC run starts a fresh log
static FILE* fh = 0;
static bool fsOpenAppend(bool truncate) { if (fh) fclose(fh); fh = fopen(PATH, truncate ? "w" : "a"); return fh != 0; }
static void fsClose() { if (fh) { fclose(fh); fh = 0; } }
static void fsWrite(const char* s, size_t n) { if (fh) fwrite(s, 1, n, fh); }
static void fsFlush() { if (fh) fflush(fh); }
static void fsRecomputeBudget() { budget = 0xFFFFFFFFu; }       // no practical limit on a PC
static void fsReadAllToSerial() {
  FILE* r = fopen(PATH, "r"); if (!r) return;
  char buf[CHUNK_BYTES + 1]; size_t n;
  while ((n = fread(buf, 1, CHUNK_BYTES, r)) > 0) { buf[n] = 0; Serial.print(buf); }
  fclose(r);
}
static void fsRemove() { fsClose(); remove(PATH); }

#elif defined(ESP32)
// ---------------------------------------------------------------- ESP32 (LittleFS on flash)
#include <LittleFS.h>
static const char* PATH = "/robot_log.txt";
static const bool  TRUNCATE_ON_BOOT = false;    // keep the log across reboots until 'K' is sent
static File fh;
static bool fsOpenAppend(bool truncate) {
  if (fh) fh.close();
  fh = LittleFS.open(PATH, truncate ? FILE_WRITE : FILE_APPEND);
  return (bool)fh;
}
static void fsClose() { if (fh) fh.close(); }
static void fsWrite(const char* s, size_t n) { if (fh) fh.write((const uint8_t*)s, n); }
static void fsFlush() { if (fh) fh.flush(); }
static void fsRecomputeBudget() {
  uint32_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  uint32_t freeBytes = total > used ? total - used : 0;
  budget = freeBytes > RESERVE_BYTES ? freeBytes - RESERVE_BYTES : 0;
}
static void fsReadAllToSerial() {
  File r = LittleFS.open(PATH, FILE_READ);
  if (!r) return;
  char buf[CHUNK_BYTES + 1];
  while (r.available()) {
    size_t n = r.read((uint8_t*)buf, CHUNK_BYTES);
    buf[n] = 0; Serial.print(buf);
  }
  r.close();
}
static void fsRemove() { fsClose(); LittleFS.remove(PATH); }

#else
// ---------------------------------------------------------------- other boards: no logging
static bool fsOpenAppend(bool) { return false; }
static void fsClose() {}
static void fsWrite(const char*, size_t) {}
static void fsFlush() {}
static void fsRecomputeBudget() { budget = 0; }
static void fsReadAllToSerial() {}
static void fsRemove() {}
static const bool TRUNCATE_ON_BOOT = false;
#endif

// ============================================================ public API
bool logEnabled() { return enabled; }
void logSetLineHook(void (*fn)(const char*)) { lineHook = fn; }
uint32_t logBytesWritten() { return written; }

void logInit() {
#if defined(ESP32) && !defined(HOST_BUILD)
  if (!LittleFS.begin(true)) { Serial.println(F("LOG: LittleFS mount failed, logging OFF")); enabled = false; return; }
#endif
  enabled = fsOpenAppend(TRUNCATE_ON_BOOT);
  fsRecomputeBudget();
  written = 0; fullReported = false; lastFlushMs = nowMs();
  if (!enabled) { Serial.println(F("LOG: cannot open log file, logging OFF")); return; }
  logLine("BOOT", "log start sim=%d nav=%d gyro_every_n=%d budget_bytes=%lu",
          (int)SIMULATION_MODE, (int)NAV_ALGORITHM, (int)LOG_GYRO_EVERY_N, (unsigned long)budget);
}

void logLine(const char* tag, const char* fmt, ...) {
  if (!enabled && !lineHook) return;
  char line[LOG_LINE_MAX];
  int n = snprintf(line, sizeof line, "%lu %s ", (unsigned long)nowMs(), tag);
  if (n < 0) return;
  if ((size_t)n >= sizeof line) n = sizeof line - 1;
  va_list ap; va_start(ap, fmt);
  int m = vsnprintf(line + n, sizeof line - n, fmt, ap);
  va_end(ap);
  size_t avail = sizeof line - n - 1;                       // room for text before the newline
  size_t textLen = m < 0 ? 0 : ((size_t)m < avail ? (size_t)m : avail);
  size_t len = (size_t)n + textLen;
  if (lineHook) {                              // the text part only, without timestamp and newline
    char text[LOG_LINE_MAX];
    memcpy(text, line + n, textLen); text[textLen] = 0;
    lineHook(text);
  }
  line[len++] = '\n';

  if (len > budget) {                          // out of space: say so once, then drop lines
    if (!fullReported) {
      fullReported = true;
      static const char msg[] = "LOG FULL: flash budget used up, later lines are not stored (send 'K' to erase)\n";
      fsWrite(msg, sizeof msg - 1); fsFlush();
    }
    return;
  }
  fsWrite(line, len);
  budget -= (uint32_t)len; written += (uint32_t)len;
  uint32_t now = nowMs();
  if (now - lastFlushMs >= FLUSH_EVERY_MS) { fsFlush(); lastFlushMs = now; }
}

void logFlush() { fsFlush(); lastFlushMs = nowMs(); }

void logDumpToSerial() {
  if (!enabled) { Serial.println(F("LOG: not available")); return; }
  fsClose();                                    // make sure every byte is on the medium
  fsFlush();
  Serial.println(F("=== LOG DUMP BEGIN ==="));
  fsReadAllToSerial();
  Serial.println();
  Serial.println(F("=== LOG DUMP END ==="));
  fsOpenAppend(false);                          // back to appending
}

void logErase() {
  if (!enabled) return;
  fsRemove();
  enabled = fsOpenAppend(true);
  fsRecomputeBudget();
  written = 0; fullReported = false;
  Serial.println(F("LOG ERASED"));
  logLine("BOOT", "log erased, new log start");
}
