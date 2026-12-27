//
// Created by KLnormal on 2026/11/9.
//

#ifndef TROBOT_CHASSIS_COOR_H
#define TROBOT_CHASSIS_COOR_H

//协调各个内容工作

#include "chassis_data_conifg.h"
#include "chassis_lqr.h"
#include "leg_controller.h"
#include "Base_data_observer.h"
#include "chassis_vel_observer.h"
#include "leg_data_observer.h"
#include "rc/dr16.h"
#include "filter/window_filter.h"
#include <array>
using namespace Controller;
using namespace Observer;


namespace Coordinator
{
    struct leg_state {
        float current_rad;
        float current_omega;
        float current_len;
        float current_speed;
    };
    typedef struct
    {
        chassis_state lqr_state;
        leg_state left_leg_state, right_leg_state;
        float step_height_diff;
    }processed_data;
    struct chassis_output
    {
        Controller::output lqr;
        out_put_tor left_leg, right_leg;
    };
    typedef enum
    {
        E_REST, // 正常运行主动停机时，双腿先收腿、受控伸腿，再撤销输出
        E_STAND,
        E_NORMAL,
        E_STEP,
        E_JUMP,
        E_ERROR,
        E_JUMP_READY
    }ctrl_enum;//用于枚举机器人当前状态
    struct chassis_command_data
    {
        float target_vel = 0.0f; // m/s
        float target_omega = 0.0f; // rad/s
        float target_leg_vel = 0.0f; // m/s
        ctrl_enum mode = E_REST;
    };
    typedef struct
    {
        float acc_z; // 机体竖直运动加速度，向上为正，已去重力，m/s²
        float leg_len, leg_len_dot, leg_len_dot2;
        float leg_theta, leg_theta_dot, leg_theta_dot2; // 相对地面竖直，含 pitch
    }support_clc_data;
    class chassis_coor
    {
    public:
        chassis_coor() = delete;
        // lqr_ctrl 为 nullptr 时跳过 LQR 计算。
        chassis_coor(ChassisLQR *lqr_ctrl, LegController *left_leg_ctrl,
            LegController *right_leg_ctrl, Base_data_observer *base_data_observer,
            Leg_observer *left_leg_observer, Leg_observer *right_leg_observer, comp_ptr motors)
        :lqr_ctrl_(lqr_ctrl), left_leg_ctrl_(left_leg_ctrl), right_leg_ctrl_(right_leg_ctrl),
        left_leg_observer_(left_leg_observer), right_leg_observer_(right_leg_observer),
        base_data_observer_(base_data_observer), motors_(motors)
        { kalman_vel_observer_.enable(); };
        void chassis_observer();//调用下面的两个私有的结构体更新内容
        void chassis_command();//解析遥控、处理保护并更新控制命令
        void chassis_scheduler();//做规划，对解析的命令转化成控制要求
        void chassis_controller();//控制机器人运动，计算机器人运动电机所需力矩
        void chassis_actuator();//输出电机力矩
        [[nodiscard]] const chassis_output& get_output() const { return output_; }
        [[nodiscard]] chassis_command_data get_command() const { return command_; }
        // 左侧地面高度减右侧，m。双轮着地时有效。
        [[nodiscard]] float get_step_height_diff() const { return chassis_.get_data().step_height_diff; }
        // 左右轮支持力，含气弹簧贡献，N，向上为正；几何死点无法反解时为 NaN。
        [[nodiscard]] std::pair<float,float> get_wheel_support() const { return wheel_support_force_; }
    //不同状态机的控制函数
    private:
        void getup();//收腿到配置最短长度并将腿调整到机体系竖直
        [[nodiscard]] bool right_leg_waiting() const {
            return command_.mode == E_STAND && !stand_right_started_;
        }
        void base_chassis_ctrl();//基础的底盘控制，腿长+移动
        void jump_ready();
        void jump_task();
        void step_up();
        [[nodiscard]] bool step_recovering() const {
            return command_.mode == E_STEP && step_phase_ != step_phase::approach;
        }
        [[nodiscard]] static bool jump_mode(ctrl_enum mode) { return mode == E_JUMP_READY || mode == E_JUMP; }
        [[nodiscard]] bool driving_mode() const {
            return command_.mode == E_NORMAL || command_.mode == E_STEP || jump_mode(command_.mode);
        }
        [[nodiscard]] bool jump_thrusting() const {
            return command_.mode == E_JUMP && fsm_.jump_ == jump_phase::thrust;
        }
        [[nodiscard]] bool lqr_active() const {
            return driving_mode() && !fsm_.off_ground_flag && !step_recovering();
        }
        [[nodiscard]] bool stopping() const {
            return stop_phase_ == stop_phase::retract || stop_phase_ == stop_phase::extend;
        }
        [[nodiscard]] bool leg_active() const {
            return driving_mode() || command_.mode == E_STAND || stopping();
        }
        void stop_retract();
        void rest();//全部电机输出0，并且重新置零所有电机和观测器的积分累计内容
        void restart();//重新置位和重新reset所有电机，然后进行enable
        [[nodiscard]] const char *debug_phase() const;
        void debug_output(uint32_t now);
    //打滑检测和机体观测相关内容
    private:
        void body_omega_clc(const processed_data& data);
        void slip_norm();//角速度误差超限时积累置信度，参数见底盘配置
    //用于上下台阶相关代码
    private:
        // 台阶接近阶段更新左右额外阻力，向后为正，N；无效时 NaN。
        // 质心参数按腿长更新，平动模型忽略腿长导数及杆臂，按平地纯滚动估计。
        void leg_force_estimate();
        void support_observer(const processed_data& data);
        void off_ground_check(ctrl_enum mode);
        std::pair<float,float> wheel_support(const support_clc_data& left, const support_clc_data& right);
    private:
        float roll_feed(float left_y, float right_y);
    //成员变量
    private:
        ChassisLQR *lqr_ctrl_;
        LegController *left_leg_ctrl_, *right_leg_ctrl_;
        Leg_observer *left_leg_observer_, *right_leg_observer_;
        Base_data_observer *base_data_observer_;
        comp_ptr motors_;
        bool state_entry_ = true, restart_pending_ = false;
        bool stand_right_started_ = false;
        unsigned leg_debug_ticks_ = 0;
        const char *last_debug_phase_ = "初始化";
        bool last_off_ground_ = false, last_slip_ = false;
        enum class step_phase { approach, swing_back, retract };
        step_phase step_phase_ = step_phase::approach;
        enum class stop_phase { idle, retract, extend, wait_rest };
        stop_phase stop_phase_ = stop_phase::idle;
        uint32_t stop_start_ms_ = 0;
        chassis_command_data command_{};
        bool remote_seen_ = false, last_start_selected_ = false, step_getup_ = false;
        unsigned off_ground_ticks_ = 0, on_ground_ticks_ = 0;
        uint32_t normal_start_ms_ = 0;
        float leg_motion_distance_ = 0.0f; // 轮编码器里程中的执行机构运动分量，m
        bool leg_motion_ready_ = false;
        float target_height_ = NORMAL_INIT_HEIGHT; // m
        chassis_state lqr_state_{};
        leg_ctrl_data left_cmd_{}, right_cmd_{};
        chassis_output output_{};
        enum class jump_phase { thrust, takeoff, flight, landing };
        struct jump_length_window {
            struct sample { float left, right; };
            std::array<sample, JUMP_STABLE_WINDOW_MS + 1> lengths{};
            uint32_t last_ms = 0;
            unsigned count = 0, index = 0;
            void reset() { count = index = 0; }
            bool update(uint32_t now, float left, float right);
        } jump_lengths_;
        struct chassis_fsm {
            jump_phase jump_ = jump_phase::thrust;
            struct slip_state {
                float left_hip_vel, right_hip_vel;//这里是髋关节的运动线速度
                /*
                 * 定义：轮子中心相对地面的线速度为vel_wheel_l/r，腿部运行的腿长为l，腿长变化速度为dot_l
                 * 腿部相对竖直方向的摆角角度为theta（使用竖直的时候为0的坐标系，是LQR那一部分的建模的腿部摆角theta）
                 * ，腿部角速度为dot_theta
                 * 于是可以得到：hip_vel = vel_wheel + l*dot_theta*cos(theta) + sin(theta)*dot_l
                 * 其中vel_wheel不是我们的轮编码器对应的轮子编码器的反馈速度，首先我们求输出轴相对地面的绝对角速度
                 * 编码器角速度为encoder_omega，输出轴角速度为out_omega，out_omega = encoder_omega + dot_GW
                 * dot_GW为电机安装杆角速度，由两关节角度和角速度解算，与虚拟腿角速度dot_theta区分。
                 * hip_gry = (right_hip_vel - left_hip_vel)/2/两轮半轮距
                 */
                float ins_yaw_gry, hip_gry;//陀螺仪获得的yaw角速度和轮子解算后的yaw转速
                float confidence; // 打滑置信度，[0,1]
                unsigned quiet_ticks;
                bool active;
            } slip_{};
            bool off_ground_flag = false;
        } fsm_{};
        support_clc_data support_data_[2]{};
        filter::moving_average_filter<SUPPORT_ACCEL_AVERAGE_SAMPLES> support_len_acc_[2]{}, support_theta_acc_[2]{};
        bool support_ready_ = false;
        std::pair<float,float> left_applied_torque_{}, right_applied_torque_{}; // 上一帧限幅后的模型扭矩，小腿/大腿
        std::pair<float,float> spring_force_{}; // 本周期左右腿气弹簧沿虚拟腿的推力，伸腿为正，N
        std::pair<float,float> wheel_support_force_{};
        struct wheel_force_history {
            float last_omega = 0.0f;
            bool sampled = false;
            filter::moving_average_filter<WHEEL_FORCE_AVERAGE_SAMPLES> alpha_filter{}, torque_filter{};
        } wheel_force_history_[2]{};
        filter::moving_average_filter<WHEEL_FORCE_AVERAGE_SAMPLES> wheel_force_acc_filter_{};
        float wheel_external_force_[2]{};
        uint32_t wheel_force_tick_ = 0;
        bool wheel_force_tick_ready_ = false;
        //受到严格保护的更新和存储函数
    private:
        //以下内容需要为订阅发布制度的结构体，想要读写数据都需要通过下面的结构体，保证数据不会被乱写乱用
        //以下构型沿用了前文已经确定的基础内容并且流出了拓展的空间，想要新加东西可以直接修改下面两个结构体
        struct base_data
        {
        public:
            [[nodiscard]] const chassis_basedata& get_data() const{return base_data_;}
            void update_data(const chassis_basedata& value) { base_data_ = value; }
        private:
            chassis_basedata base_data_ = {};
        };//基础的经过简单加工后的电机数据
        struct chassis_data
        {
        public:
            [[nodiscard]] const processed_data& get_data() const{return processed_data_;}
            void update_data(const processed_data& value) { processed_data_ = value; }
        private:
            processed_data processed_data_ = {};
        };//更新初步加工后的观测数据
        base_data base_;
        chassis_data chassis_;
        ChassisVelObserver kalman_vel_observer_{};
    };
}


#endif //TROBOT_CHASSIS_COOR_H
