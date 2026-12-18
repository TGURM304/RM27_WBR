//
// Created by KLnormal on 2026/12/17.
//

#include "firc_feed.h"
#include <algorithm>
#include <cmath>

float firc_feed::compensation(float target, float omega, const params *p)
{
    if (!p || !std::isfinite(target) || !std::isfinite(omega) ||
        !std::isfinite(p->static_torque) || p->static_torque < 0.0f ||
        !std::isfinite(p->static_activation) || p->static_activation <= 0.0f ||
        !std::isfinite(p->coulomb) || p->coulomb < 0.0f ||
        !std::isfinite(p->viscous) || p->viscous < 0.0f ||
        !std::isfinite(p->dynamic_ratio) || p->dynamic_ratio < 0.0f ||
        !std::isfinite(p->dynamic_activation) || p->dynamic_activation <= 0.0f ||
        !std::isfinite(p->omega_low) || p->omega_low < 0.0f ||
        !std::isfinite(p->omega_high) || p->omega_high <= p->omega_low ||
        !std::isfinite(p->max_speed) || p->max_speed < p->omega_high) return 0.0f;

    const float speed = std::abs(omega);
    const float u = std::clamp((speed - p->omega_low) / (p->omega_high - p->omega_low), 0.0f, 1.0f);
    const float weight = u * u * (3.0f - 2.0f * u);
    const float stationary = p->static_torque * std::tanh(target / p->static_activation);
    const float resistance = p->coulomb + p->viscous * std::min(speed, p->max_speed);
    const float moving = p->dynamic_ratio * resistance * std::tanh(omega / p->dynamic_activation);
    const float delta = (1.0f - weight) * stationary + weight * moving;
    return std::isfinite(delta) ? delta : 0.0f;
}

float firc_feed::torque_command(float target, float omega, const params *p, float torque_limit)
{
    if (!std::isfinite(target) || !std::isfinite(torque_limit) || torque_limit <= 0.0f) return 0.0f;
    return std::clamp(target + compensation(target, omega, p), -torque_limit, torque_limit);
}
