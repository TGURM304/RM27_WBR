// 离线校验。模拟单腿的轴向质量、弹簧与库仑摩擦，绝不连接硬件。
#include "gas_spring_test.h"
#include "alg/gas_spring.h"
#include "leg_vmc.h"
#include <cassert>
#include <cstdio>
#include <numbers>

using namespace spring_test;
constexpr double pi = std::numbers::pi;
struct Rig {
    Experiment test;
    Input in{};
    Observer::Leg_observer observer;
    double length = .23, v = 0, angle = 2.65, omega = 0;
    Frame f{};
    uint32_t seq = 0;

    Frame step(int sl, int sr, FILE *file = nullptr, int age = 0, int joint_age = 0) {
        in.ms++;
        in.sl = sl;
        in.sr = sr;
        in.joints_ok = in.ins_ok = true;
        in.remote_ms = in.ms - age;
        in.small_ms = in.big_ms = in.ms - joint_age;
        auto& leg = in.leg;
        // 接地组按固定高差近似轮子滚动，固定组由力矩控制。
        if (file && f.group % 2 == 0 && f.stage == Stage::idle) angle = pi-asin(.08/length);
        const double q = acos((length*length - .21*.21 - .25*.25) / (.42*.25));
        double lo = 0, hi = pi;
        for (int i = 0; i < 26; ++i) {
            const double h = (lo + hi) * .5;
            if (h + asin(.84*sin(h)) < q) lo = h; else hi = h;
        }
        leg.joint_big = angle + atan2(.25*sin(q), .21 + .25*cos(q));
        leg.joint_small = leg.joint_big - lo - hi;
        observer.leg_tick(leg.joint_small,leg.joint_big,leg.joint_small,leg.joint_big);
        leg = observer.get_leg_data().first;
        in.small_nm = f.cmd_small;
        in.big_nm = f.cmd_big;
        Stage last = f.stage;
        f = test.update(in);
        f.cmd_ms = in.ms;
        if (file && (f.stage != last || (f.stage != Stage::aborted && in.ms % (WHEEL_CHASSIS_HZ / GS_SAMPLE_HZ) == 0))) {
            f.seq = seq++;
            seal(f);
            assert(fwrite(&f, sizeof(f), 1, file) == 1);
        }
        assert(std::isfinite(f.cmd_force) && fabs(f.cmd_small)<=40 && fabs(f.cmd_big)<=40);
        if (f.stage == Stage::idle || f.stage >= Stage::complete) {
            assert(f.cmd_small == 0 && f.cmd_big == 0);
            return f;
        }
        // 人工真值 Fc = 400 - 40β，右腿多 10 N，自由接地组附加 5 N 载荷。
        const double beta = pi-q, t = beta+.121823982;
        const double x = .21-.04937*cos(t)-.051*cos(.827635131);
        const double y = .04937*sin(t)-.051*sin(.827635131);
        const double k = .04937*length*(x*sin(t)+y*cos(t))/(.21*.25*hypot(x,y)*sin(beta));
        const double load = k*(400-40*beta+(f.group>=2?10:0)) - (f.group%2?0:5);
        v += .001*(f.cmd_force + load - 10*v - 2*tanh(v/.002))/2;
        length += .001*v;
        if (length > .36) { length = .36; v = 0; } // 模拟无驱动时的伸长限位
        omega += .001*(f.cmd_moment-omega)/.14;
        angle += .001*omega;
        if (f.group%2==0 || f.stage == Stage::retract || f.stage == Stage::recover)
            angle = pi-asin(.08/length);
        return f;
    }
    void arm() {
        angle = pi - asin(.08 / length);
        for(int i=0;i<150;++i) step(-1,-1);
        assert(step(0,-1).stage==Stage::retract);
    }
};

// 固定实测位置，核对前馈方向、渐入、PID 叠加和堵转保护。
static void check_compensation() {
    for (float length : {GS_LEN_MIN, .25f, GS_LEN_MAX}) {
        Rig r;
        r.length = length;
        r.angle = pi - asin(.08 / length);
        r.arm();
        assert(fabs(r.f.cmd_force) < .01f);
        const auto [small, big] = gas_spring::compensation(r.f.small, r.f.big);
        controller::pid speed_pid{300, 30, 0, 150, 180};
        for (unsigned i = 1; i <= GS_COMP_RAMP_MS + 10; ++i) {
            r.length = length;
            r.angle = pi - asin(.08 / length);
            r.v = 0;
            const auto f = r.step(0, -1);
            assert(f.stage == Stage::retract && !f.limited);
            const float target_speed = f.ref_speed + 12 * (f.ref_len - f.length);
            const float pid = speed_pid.update(f.speed, target_speed, .001f);
            const auto [s, b] = vmc_pol_clc(f.small, f.big, 0, pid);
            const float gain = std::min(1.f, float(i) / GS_COMP_RAMP_MS);
            assert(fabs(f.cmd_small - s - gain * small) < .001f);
            assert(fabs(f.cmd_big - b - gain * big) < .001f);
        }
        if (length == GS_LEN_MIN) continue;
        for (int i = 0; i < 1500 && r.f.stage != Stage::aborted; ++i) {
            r.length = length;
            r.angle = pi - asin(.08 / length);
            r.v = 0;
            r.step(0, -1);
        }
        assert(r.f.fault == Fault::limit && r.f.cmd_small == 0 && r.f.cmd_big == 0);
    }
}

// 固定最大采样腿长，注入速度误差，单独检验 PID 限幅与前馈叠加。
static void check_pid_limit() {
    Rig r;
    r.length = GS_LEN_MAX;
    r.angle = pi - asin(.08 / r.length);
    r.arm();
    const auto step = [&](float speed) {
        auto& in = r.in;
        ++in.ms;
        in.remote_ms = in.small_ms = in.big_ms = in.ms;
        in.leg.leg_len_dot = speed;
        return r.test.update(in);
    };
    for (unsigned i = 0; i < GS_COMP_RAMP_MS; ++i) step(0);
    // 连续超过旧的 150 N 总力阈值，PID 未饱和，不应触发限幅或停机。
    for (int i = 0; i < 120; ++i) {
        const auto f = step(.16f);
        assert(f.stage == Stage::retract && !f.limited && f.cmd_force < -150.f);
    }
    for (float speed : {.6f, -.6f}) {
        const auto f = step(speed);
        const auto [small, big] = gas_spring::compensation(f.small, f.big);
        const float pid = -copysignf(80.f, speed);
        const auto [s, b] = vmc_pol_clc(f.small, f.big, 0, pid);
        assert(f.limited && f.stage == Stage::retract);
        assert(fabs(f.cmd_small - (small + s)) < .001f);
        assert(fabs(f.cmd_big - (big + b)) < .001f);
        assert(fabs(f.cmd_force - (pid - gas_spring::force(f.beta))) < .001f);
    }
    for (int i = 0; i < 97; ++i) assert(step(.6f).stage == Stage::retract);
    const auto stopped = step(.6f);
    assert(stopped.stage == Stage::aborted && stopped.fault == Fault::limit);
}

// 同一故障保持锁定，恢复通信、双下档及再次启动都不能恢复输出。
static void check_latch(Rig& r, Fault fault) {
    assert(r.f.stage == Stage::aborted && r.f.fault == fault);
    for (int i = 0; i < 1500; ++i) {
        const auto f = r.step(i < 1200 ? -1 : 0, -1);
        assert(f.stage == Stage::aborted && f.fault == fault);
        assert(f.cmd_small == 0 && f.cmd_big == 0);
    }
}

static void check_faults() {
    Rig initial;
    for(int i=0;i<300;++i) assert(initial.step(0,-1).stage==Stage::idle);
    initial.arm();
    initial.step(0,-1,nullptr,100);
    check_latch(initial, Fault::remote);
    Rig joint;
    joint.arm();
    joint.step(0,-1,nullptr,0,11);
    check_latch(joint, Fault::joint);
    Rig stop;
    stop.arm();
    stop.step(-1,-1);
    check_latch(stop, Fault::stop);
    Rig early;
    early.arm();
    for(int i=0;i<6000;++i) assert(early.step(0,0).stage==Stage::retract);
    assert(early.f.group==0 && early.f.attempt==1);
    for(int i=0;i<2000 && early.f.stage!=Stage::ready;++i) early.step(0,-1);
    assert(early.f.stage==Stage::ready);
    assert(early.step(0,0).stage==Stage::extend);
    for(int i=0;i<400;++i) early.step(0,0);
    early.step(0,0,nullptr,100);
    check_latch(early, Fault::remote);
    Rig posture;
    posture.arm();
    posture.in.pitch = .9f;
    posture.step(0,-1);
    posture.in.pitch = 0;
    check_latch(posture, Fault::posture);
    Rig timing;
    timing.arm();
    timing.in.ms += 6;
    timing.step(0,-1);
    check_latch(timing, Fault::timing);
}

// 从同一真实阶段快照分别注入界内和界外偏差，避免扰动后续采样。
static void check_angle(const Rig& r, float degrees, bool abort) {
    auto test = r.test;
    auto in = r.in;
    ++in.ms;
    in.leg.leg_phi = r.f.ref_phi - degrees * pi / 180;
    in.leg.leg_phi_dot = 0;
    const auto f = test.update(in);
    if (abort) {
        assert(f.stage == Stage::aborted && f.fault == Fault::tracking);
    } else {
        assert(f.stage == r.f.stage && f.fault == Fault::none);
        if (degrees == 1) {
            const float expected = (10.f + .001f) * 10.f * (pi/180);
            assert(fabs(f.cmd_moment - expected) < .001f);
        }
    }
}

int main(int argc, char **argv) {
    assert(argc==2);
    check_compensation();
    check_pid_limit();
    check_faults();

    FILE *file=fopen(argv[1],"wb");
    assert(file);
    Rig r;
    for(unsigned group=0;group<4;++group) {
        r.length=.36; r.v=0; r.angle=pi-asin(.08/r.length); r.omega=0;
        for(int i=0;i<200;++i) r.step(-1,-1,file);
        assert(r.test.left()==(group<2));
        bool running=false;
        for(int i=0;i<100000;++i) {
            const Stage previous = r.f.stage;
            auto f=r.step(0,running?0:-1,file);
            if (f.stage != previous && f.stage == Stage::raise) {
                check_angle(r, 1, false);
                check_angle(r, 25, false);
                check_angle(r, 31, true);
            }
            if (group%2 && f.stage != previous && f.stage == Stage::extend) {
                check_angle(r, 8, false);
                check_angle(r, 11, true);
            }
            if (f.stage >= Stage::ready && f.stage <= Stage::unload)
                assert(f.ref_len >= GS_LEN_MIN && f.ref_len <= GS_LEN_MAX);
            if(f.stage==Stage::aborted) {
                fprintf(stderr,"fault %u at %u len=%.4f phi=%.4f\n",unsigned(f.fault),f.ms,f.length,f.phi);
                return 1;
            }
            if (f.stage==Stage::ready) {
                if (group%2) assert(cos(f.phi)<-.998);
                running=true;
            }
            if(f.stage>=Stage::complete) break;
        }
        assert(r.f.round==3 && r.f.group==group);
        for(int i=0;i<300;++i)
            assert(r.step(0,0,file).stage==(group==3?Stage::done:Stage::complete));
    }
    assert(r.step(-1,-1).stage==Stage::done);
    fclose(file);
    printf("PASS: remote guards, fault latch, cascaded PID, angle limits, A-D, %u simulated frames\n",r.seq);
}
