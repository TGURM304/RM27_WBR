#include "gas_spring.h"

#include "chassis_data_conifg.h"
#include "leg_vmc.h"
#include <algorithm>
#include <cmath>
#include <numbers>

// 安装点按气弹簧图纸命名，图中膝关节 B 对应五连杆的 G。
#define GAS_SPRING_LS (0.051f)          // AD，m
#define GAS_SPRING_LM (0.04937f)        // BC，m
#define GAS_SPRING_THETA (0.827635131f) // ∠BAD，rad
#define GAS_SPRING_ALPHA (0.121823982f) // ∠WBC，rad
#define GAS_SPRING_MIN_SIN (1.0e-4f)

// 2026-12-26 固定摆角采样，左腿 B 组、右腿 D 组。β 单位 rad，Fc = a0 + a1 β + a2 β²，单位 N。
#define GAS_SPRING_LEFT_MIN_RAD  (0.813597381f)
#define GAS_SPRING_LEFT_MAX_RAD  (1.527298212f)
#define GAS_SPRING_LEFT_A0       (907.510709f)
#define GAS_SPRING_LEFT_A1       (-621.459709f)
#define GAS_SPRING_LEFT_A2       (184.473028f)
#define GAS_SPRING_RIGHT_MIN_RAD (0.815488756f)
#define GAS_SPRING_RIGHT_MAX_RAD (1.471099377f)
#define GAS_SPRING_RIGHT_A0      (745.430293f)
#define GAS_SPRING_RIGHT_A1      (-364.315923f)
#define GAS_SPRING_RIGHT_A2      (95.508976f)

// 仅将拟合自变量限制在实测范围内，避免收腿到 155 mm 时外推推力。
static float axial_force(gas_spring::side leg, float knee_rad) {
    if (leg == gas_spring::side::left) {
        const float beta = std::clamp(knee_rad, GAS_SPRING_LEFT_MIN_RAD, GAS_SPRING_LEFT_MAX_RAD);
        return GAS_SPRING_LEFT_A0 + beta * (GAS_SPRING_LEFT_A1 + beta * GAS_SPRING_LEFT_A2);
    }
    const float beta = std::clamp(knee_rad, GAS_SPRING_RIGHT_MIN_RAD, GAS_SPRING_RIGHT_MAX_RAD);
    return GAS_SPRING_RIGHT_A0 + beta * (GAS_SPRING_RIGHT_A1 + beta * GAS_SPRING_RIGHT_A2);
}

float gas_spring::force(side leg, float knee_rad) {
    if (!(knee_rad > 0.0f && knee_rad < std::numbers::pi_v<float>)) return NAN;
    const float sin_knee = sinf(knee_rad);
    if (sin_knee < GAS_SPRING_MIN_SIN) return NAN;

    const float phi = knee_rad + GAS_SPRING_ALPHA;
    const float sin_phi = sinf(phi), cos_phi = cosf(phi);
    const float dx = LEG_LEN_AG - GAS_SPRING_LM * cos_phi - GAS_SPRING_LS * cosf(GAS_SPRING_THETA);
    const float dy = GAS_SPRING_LM * sin_phi - GAS_SPRING_LS * sinf(GAS_SPRING_THETA);
    const float spring_len = sqrtf(dx * dx + dy * dy);
    if (!(spring_len > 0.0f)) return NAN;

    // 膝内角增大为正，保留弹簧作用线越过膝关节时的力矩方向。
    const float knee_torque = axial_force(leg, knee_rad) * GAS_SPRING_LM * (dx * sin_phi + dy * cos_phi) / spring_len;
    const float leg_len = sqrtf(LEG_LEN_AG * LEG_LEN_AG + LEG_LEN_GW * LEG_LEN_GW
                                - 2.0f * LEG_LEN_AG * LEG_LEN_GW * cosf(knee_rad));
    // 虚功等价：F = τ / (dL / dβ)。
    return knee_torque * leg_len / (LEG_LEN_AG * LEG_LEN_GW * sin_knee);
}

std::pair<float, float> gas_spring::compensation(side leg, float small_rad, float big_rad) {
    constexpr float pi = std::numbers::pi_v<float>;
    // 沿用 Leg_observer 的五连杆分支，膝内角是 AG 与 GW 方向差的补角。
    float delta = fmodf(big_rad - small_rad, 2.0f * pi);
    if (delta < 0.0f) delta += 2.0f * pi;
    const float half_angle = 0.5f * delta;
    const float knee_rad = pi - half_angle - asinf(sinf(half_angle) * LEG_LEN_AD / LEG_LEN_CD);
    const float spring_force = force(leg, knee_rad);
    if (!std::isfinite(spring_force)) return {NAN, NAN};
    return vmc_pol_clc(small_rad, big_rad, 0.0f, -spring_force);
}
