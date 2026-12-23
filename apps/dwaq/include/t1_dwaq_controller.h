#pragma once

#include "t1_dwaq_options.h"

namespace t1_dwaq_app {
// 实现在 src/controller.cpp：执行所选检查模式，或初始化并运行控制器。
int RunController(const Options& options);
}  // namespace t1_dwaq_app
