// check_config: reads a vehicle file, prints every error and warning from check_vehicle().
// Usage: ./build/check_config [path]      (default: config/vehicle.cfg). Exit code 1 if there are errors.
#include <cstdio>
#include "vehicle_check.h"

int main(int argc, char** argv) {
    const char* path = argc > 1 ? argv[1] : "config/vehicle.cfg";
    try {
        Cfg c(path);
        CheckReport r = check_vehicle(c);
        for (const auto& e : r.errors)   std::printf("ERROR   %s\n", e.c_str());
        for (const auto& w : r.warnings) std::printf("WARNING %s\n", w.c_str());
        std::printf("%s: %zu error(s), %zu warning(s)\n", path, r.errors.size(), r.warnings.size());
        return r.ok() ? 0 : 1;
    } catch (const std::exception& e) { std::printf("ERROR   %s\n", e.what()); return 1; }
}
