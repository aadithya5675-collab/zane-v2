#pragma once
#include <map>
#include <string>
std::map<std::string, int> flash;
struct Preferences {
  void begin(const char *) {}
  int getInt(const char *k, int d) { return flash.count(k) ? flash[k] : d; }
  void putInt(const char *k, int x) { flash[k] = x; }
};
