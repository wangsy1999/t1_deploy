#pragma once

#include <string>
#include "t1_control_options.h"

namespace t1_dwaq_app {
enum class Mode { Control, ReadOnly, CheckPolicy, CheckJoystick, Help };

struct Options : t1_control::RuntimeOptions {
    Mode mode = Mode::Control;
    std::string program;
    int help_exit_code = 0;
    std::string joystick;
    bool reset_only = false;
};

// 实现在 src/options.cpp：解析启动参数并检查组合是否合法。
Options ParseOptions(int argc, char** argv);
void PrintUsage(const std::string& program);
}  // namespace t1_dwaq_app
