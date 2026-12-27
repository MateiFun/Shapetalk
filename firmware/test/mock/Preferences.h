#pragma once
#include <map>
#include <string>
#include <cstring>
struct Preferences {
  static std::map<std::string, std::string>& flash() { static std::map<std::string, std::string> f; return f; }
  bool begin(const char*, bool = false, const char* = nullptr) { return true; }
  void end() {}
  size_t putBytes(const char* k, const void* v, size_t n) { flash()[k] = std::string((const char*)v, n); return n; }
  size_t getBytes(const char* k, void* b, size_t max) { auto i = flash().find(k); if (i == flash().end() || i->second.size() > max) return 0; memcpy(b, i->second.data(), i->second.size()); return i->second.size(); }
};
