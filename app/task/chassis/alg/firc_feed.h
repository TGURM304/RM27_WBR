//
// Created by KLnormal on 2026/12/17.
//

#ifndef TROBOT_FIRC_FEED_H
#define TROBOT_FIRC_FEED_H


class firc_feed
{
public:
    struct params {
        float static_torque;      // N·m
        float static_activation;  // N·m
        float coulomb;            // N·m
        float viscous;            // N·m·s/rad
        float dynamic_ratio;
        float dynamic_activation; // rad/s
        float omega_low;          // rad/s
        float omega_high;         // rad/s
        float max_speed;          // 阻力曲线的辨识上限，rad/s
    };

    // target (N·m) 和 omega (rad/s) 使用同一输出轴正方向。空参数指针关闭补偿。
    [[nodiscard]] static float compensation(float target, float omega, const params *p);
    [[nodiscard]] static float torque_command(float target, float omega, const params *p, float torque_limit);
};


#endif //TROBOT_FIRC_FEED_H
