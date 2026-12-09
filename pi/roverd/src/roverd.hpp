// roverd: the rover's bus adapter (robo-control docs/interfaces.md sections 1, 2, 4, 5).
#pragma once

#include <map>
#include <string>

namespace roverd {

struct Options {
    std::string serial;
    std::string robot_id = "rover";
    std::map<std::string, std::string> cameras;
    bool simulated = false;
    std::string description_commit;
    int drive_trim = 0;  // tenths of a percent, -300..300: positive slows the left wheel, negative the right
    std::string drive_trim_why;  // what decided it (resolve_drive_trim), for the start log
    int home_pan = 0;  // the pan, in degrees (0 straight ahead, + left), of the rover's HOME state
};

// Opens the bus from the ROBO_* environment and runs until SIGINT/SIGTERM. Returns the exit code.
int run(const Options& opts);

const char* version();

}  // namespace roverd
