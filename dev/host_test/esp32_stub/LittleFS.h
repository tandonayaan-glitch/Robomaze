// LittleFS.h - PC stub of the ESP32 Arduino LittleFS/File API. ONLY for compile-checking the
// ESP32 branch of data_log.cpp on a PC (g++ -c -DESP32=1 -I esp32_stub). Not used by the real build.
#pragma once
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>

#define FILE_READ   "r"
#define FILE_WRITE  "w"
#define FILE_APPEND "a"

class File {
 public:
  FILE* f = nullptr;
  operator bool() const { return f != nullptr; }
  size_t write(const uint8_t* b, size_t n) { return f ? fwrite(b, 1, n, f) : 0; }
  size_t read(uint8_t* b, size_t n) { return f ? fread(b, 1, n, f) : 0; }
  bool available() { return f && !feof(f); }
  void flush() { if (f) fflush(f); }
  void close() { if (f) { fclose(f); f = nullptr; } }
};

class LittleFSClass {
 public:
  bool begin(bool) { return true; }
  File open(const char* path, const char* mode) { File x; x.f = fopen(path, mode); return x; }
  bool remove(const char* path) { return ::remove(path) == 0; }
  uint32_t totalBytes() { return 1310720; }
  uint32_t usedBytes() { return 0; }
};
extern LittleFSClass LittleFS;
