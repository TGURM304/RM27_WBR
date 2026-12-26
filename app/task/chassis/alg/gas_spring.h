#ifndef TROBOT_GAS_SPRING_H
#define TROBOT_GAS_SPRING_H

#include <utility>

namespace gas_spring {
enum class side { left, right };

// 指定侧气弹簧沿虚拟腿的等效推力（N），伸腿为正。膝内角 ∠AGW（rad）随伸腿增大。
// 超出拟合区间时只保持气弹簧轴向力，传动比仍按实际膝角计算。奇异或无效时返回 NaN。
[[nodiscard]] float force(side leg, float knee_rad);

// 输入与 VMC 一致的两根驱动摆杆角（rad），返回抵消弹簧所需的小腿、大腿模型力矩（N·m）。
// 无效构型返回 NaN，由调用方统一处理两腿输出。
[[nodiscard]] std::pair<float, float> compensation(side leg, float small_rad, float big_rad);
}

#endif // TROBOT_GAS_SPRING_H
