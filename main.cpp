#include <cstdlib>
#include <cstring>

#include "app/app.hpp"

int main(int argc, char** argv) {
  trails::AppConfig config;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--selftest") == 0) {
      config.selfTest = true;
    } else if (std::strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
      config.width = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
      config.height = std::atoi(argv[++i]);
    }
  }

  return trails::runApp(config);
}
