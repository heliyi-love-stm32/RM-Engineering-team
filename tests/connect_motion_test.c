/* Host-only motion tests. Build with connect_motion.c and -Isource/task/connect_Task.
 * First-order simulated drives exercise encoder wrap, load differences and faults.
 * No hardware access. The plant is not a model of actual friction or inertia. */
#include "connect_motion.h"
extern int printf(const char *, ...);
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s (state %d, fault %d)\n", \
    __LINE__, #c, Connect_Debug.state, Connect_Debug.fault); return 1; } } while (0)

static connect_sample_t s[4];
static double pos[4], speed[4];
static uint32_t ms;
static unsigned frozen;
static double absolute(double x) { return x < 0 ? -x : x; }

static int stopped(void)
{
    for (int i = 0; i < 4; ++i)
        if (Connect_Debug.current[i]) return 0;
    return 1;
}

static int screws_stopped(void)
{
    return Connect_Debug.current[0] == 0 && Connect_Debug.current[1] == 0;
}

static void cycle(unsigned sw, int duration)
{
    for (int t = 0; t < duration; t += CONNECT_PERIOD_MS) {
        for (int i = 0; i < 4; ++i) {
            if ((frozen >> i) & 1) continue;
            double out = Connect_Debug.current[i] * (i & 1 ? 0.91 : 1.07);
            speed[i] += (out - speed[i]) * 0.032;
            pos[i] += speed[i] * 8192.0 * CONNECT_PERIOD_MS / 60000.0;
            s[i].angle = ((int)pos[i] + 8175 - i * 1901) & 8191;
            s[i].rpm = (int16_t)(speed[i] + (speed[i] >= 0 ? 0.5 : -0.5));
            ++s[i].count;
            s[i].length = 8;
        }
        ms += CONNECT_PERIOD_MS;
        Connect_Step(ms, sw, 1, s);
    }
}

static void start(void)
{
    Connect_Reset();
    frozen = 0;
    ms = 0xfffffe00U;
    for (int i = 0; i < 4; ++i) {
        pos[i] = speed[i] = 0;
        s[i] = (connect_sample_t){0};
    }
    cycle(3, 160);
    cycle(1, 3000);
}

static int at(double fraction)
{
    for (int i = 0; i < 4; ++i) {
        double goal = fraction * (i < 2 ? CONNECT_SCREW_TURNS : CONNECT_GEAR_DEGREES / 360.0);
        if (absolute(Connect_Debug.turns[i] - goal) > 0.0025) return 0;
    }
    return 1;
}

/* Mirrored M2006s on one carriage. Simulated gear play gives the two
 * encoders a small relative offset after engagement. Test only, not a
 * calibrated force or inertia model. */
static int rack_cycle(int threshold, double lash, int blocked)
{
    Connect_Reset();
    frozen = 0;
    ms = 0;
    for (int i = 0; i < 4; ++i) {
        pos[i] = speed[i] = 0;
        s[i] = (connect_sample_t){0};
    }
    cycle(3,160);
    frozen = 12;
    double shaft = 0, rpm = 0, max_diff = 0, peak = 0;
    int oppose = 0;
    for(int t=0; t<54000 && !Connect_Debug.fault &&
        Connect_Debug.state != CONNECT_RACK_STOPPED; t+=2) {
        double left = -Connect_Debug.current[2], right = Connect_Debug.current[3];
        if (absolute(left)>peak) peak=absolute(left);
        if (absolute(right)>peak) peak=absolute(right);
        if (absolute(left-right)>max_diff) max_diff=absolute(left-right);
        if (left*right<0) ++oppose;
        double command = (left+right)*0.5;
        double friction = absolute(rpm)<0.5 ? threshold : threshold*0.85;
        double out = absolute(command) <= friction ? 0.0 :
                     command + (command<0 ? friction : -friction);
        rpm += (out-rpm)*0.032;
        shaft += rpm*8192.0*CONNECT_PERIOD_MS/60000.0;
        double travel = shaft/(8192.0*36.0);
        double takeup = travel <= 0 ? 0 : travel >= 0.01 ? 1 : travel/0.01;
        for(int i=2; i<4; ++i) {
            int sign = i==2 ? -1 : 1;
            double encoder = sign*shaft + takeup*lash*0.5*8192.0*36.0;
            s[i].angle = ((int)encoder + 8175 - i*1901) & 8191;
            s[i].rpm = (int16_t)(sign*(rpm+(rpm>=0 ? 0.5 : -0.5)));
            ++s[i].count;
        }
        cycle(t < 27000 ? 1 : 2, CONNECT_PERIOD_MS);
        if(t==26998 && !blocked) CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    }
    printf("resist=%d lash=%.4f fault=%d state=%d diff=%.0f peak=%.0f opposing=%d\n",
          threshold,lash,Connect_Debug.fault,Connect_Debug.state,max_diff,peak,oppose);
    CHECK(oppose == 0);
    if (blocked) CHECK(Connect_Debug.state == CONNECT_RACK_STOPPED && stopped());
    else CHECK(peak <= 1300 && Connect_Debug.state == CONNECT_HOME && at(0));
    frozen=0;
    return 0;
}


/* Regression for a loaded rack and a lightly loaded opposite drive.
 * Model independent take-up before firm engagement, in raw command units.
 * This complements the rigid carriage model above. */
static int uneven_rack(int loaded_id, double friction)
{
    Connect_Reset();
    frozen = 0;
    ms = 0;
    for (int i = 0; i < 4; ++i) {
        pos[i] = speed[i] = 0;
        s[i] = (connect_sample_t){0};
    }
    cycle(3, 160);
    double peak_skew = 0;
    for (int t = 0; t < 54000; t += CONNECT_PERIOD_MS) {
        CHECK(Connect_Debug.current[2] * Connect_Debug.current[3] <= 0);
        for (int i = 2; i < 4; ++i) {
            double cmd = Connect_Debug.current[i];
            CHECK(absolute(cmd) <= 1300);
            double drag = i + 1 == loaded_id ? friction : 60.0;
            if (absolute(speed[i]) > 0.5) drag *= 0.8;
            double net = absolute(cmd) <= drag ? 0 : cmd + (cmd < 0 ? drag : -drag);
            speed[i] += (net - speed[i]) * 0.032;
            pos[i] += speed[i] * 8192.0 * CONNECT_PERIOD_MS / 60000.0;
            s[i].angle = ((int)pos[i] + 8175 - i * 1901) & 8191;
            s[i].rpm = (int16_t)(speed[i] + (speed[i] >= 0 ? 0.5 : -0.5));
            ++s[i].count;
        }
        frozen = 12; /* Gear feedback provided above. Only simulate screws in cycle(). */
        cycle(t < 27000 ? 1 : 2, CONNECT_PERIOD_MS);
        frozen = 0;
        CHECK(Connect_Debug.fault == CONNECT_OK);
        double skew = absolute(Connect_Debug.turns[2] - Connect_Debug.turns[3]) * 360.0;
        if (skew > peak_skew) peak_skew = skew;
        if (t + CONNECT_PERIOD_MS == 27000) CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    }
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    printf("loaded ID %d friction %.0f max skew %.3f deg\n", loaded_id, friction, peak_skew);
    CHECK(peak_skew < 2.0);
    return 0;
}

static int blocked_rack_restart(void)
{
    Connect_Reset();
    frozen = 0;
    ms = 0;
    for (int i = 0; i < 4; ++i) {
        pos[i] = speed[i] = 0;
        s[i] = (connect_sample_t){0};
    }
    cycle(3, 160);
    frozen = 12;
    for (int t = 0; t < 5000 && Connect_Debug.state != CONNECT_RACK_STOPPED &&
         Connect_Debug.fault == CONNECT_OK; t += 2) {
        ++s[2].count;
        ++s[3].count;
        cycle(1, 2);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_OK &&
          Connect_Debug.state == CONNECT_RACK_STOPPED &&
          Connect_Debug.rack_stop_reason == CONNECT_TRACKING_ERROR);
    for (int t = 0; t < 100; t += 2) {
        ++s[2].count;
        ++s[3].count;
        cycle(1, 2);
    }
    CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED);
    for (int t = 0; t < 40; t += 2) {
        ++s[2].count;
        ++s[3].count;
        cycle(3, 2);
    }
    CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED);
    for (int t = 0; t < 40; t += 2) {
        ++s[2].count;
        ++s[3].count;
        cycle(1, 2);
    }
    CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED &&
          Connect_Debug.rack_alignment_required);
    /* Simulate manual alignment with all outputs off, while the switch stays up. */
    double target = 0.5 * (Connect_Debug.turns[0] + Connect_Debug.turns[1]) /
                    CONNECT_SCREW_TURNS * (CONNECT_GEAR_DEGREES / 360.0) *
                    CONNECT_P36 * 8192.0;
    for (int t = 0; t < 1000; t += 2) {
        for (int i = 2; i < 4; ++i) {
            double goal = i == 2 ? -target : target;
            double delta = goal - pos[i];
            if (delta > 1000) delta = 1000;
            if (delta < -1000) delta = -1000;
            pos[i] += delta;
            s[i].angle = ((int)pos[i] + 8175 - i * 1901) & 8191;
            ++s[i].count;
        }
        cycle(1, 2);
        CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED);
    }
    for (int t = 0; t < 40; t += 2) {
        ++s[2].count;
        ++s[3].count;
        cycle(3, 2);
    }
    int resumed = 0;
    for (int t = 0; t < 5000 && Connect_Debug.fault == CONNECT_OK; t += 2) {
        ++s[2].count;
        ++s[3].count;
        cycle(1, 2);
        if (Connect_Debug.state != CONNECT_RACK_STOPPED) resumed = 1;
        if (resumed && Connect_Debug.state == CONNECT_RACK_STOPPED) break;
    }
    CHECK(resumed && stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED &&
          Connect_Debug.rack_stop_reason == CONNECT_TRACKING_ERROR);
    frozen = 0;
    return 0;
}

static int single_rack_pair_fault(void)
{
    Connect_Reset();
    frozen = 0;
    ms = 0;
    for (int i = 0; i < 4; ++i) {
        pos[i] = speed[i] = 0;
        s[i] = (connect_sample_t){0};
    }
    cycle(3, 160);
    frozen = 4;
    s[2].feedback_current = -550;
    for (int j = 0; j < 1000 && !Connect_Debug.fault &&
         Connect_Debug.state != CONNECT_RACK_STOPPED; ++j) {
        ++s[2].count;
        cycle(1, 2);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_PAIR_ERROR);
    CHECK(Connect_Debug.fault_state == CONNECT_EXTENDING && Connect_Debug.fault_sw2 == 1);
    CHECK(Connect_Debug.fault_command[2] < 0 && Connect_Debug.feedback_current[2] == -550);
    frozen = 0;
    cycle(3, 1000);
    CHECK(stopped() && Connect_Debug.state == CONNECT_FAULT && Connect_Debug.fault_sw2 == 1);
    CHECK(Connect_Debug.sw2 == 3 && Connect_Debug.feedback_current[2] == -550);
    return 0;
}


int main(void)
{
    CHECK(blocked_rack_restart() == 0);
    printf("blocked rack restart PASS\n");
    CHECK(single_rack_pair_fault() == 0);
    printf("single rack pair fault PASS\n");
    Connect_Reset();
    cycle(1, 500);
    CHECK(Connect_Debug.state == CONNECT_WAIT_MIDDLE && stopped());
    cycle(2, 500);
    CHECK(Connect_Debug.state == CONNECT_WAIT_MIDDLE && stopped());
    cycle(3, 150);
    CHECK(Connect_Debug.state == CONNECT_STOPPED && at(0) && stopped());
    /* 第一次可以直接反转。抖动、回中、暂停均不重新选行程。 */
    cycle(1, 12);
    cycle(3, 60);
    CHECK(Connect_Debug.first_sw2 == 0 && stopped());
    cycle(2, 3000);
    CHECK(Connect_Debug.first_sw2 == 2 && Connect_Debug.state == CONNECT_RETURNING);
    CHECK(speed[0]<0 && speed[1]<0 && speed[2]>0 && speed[3]<0);
    cycle(3, 2);
    CHECK(screws_stopped() && Connect_Debug.state == CONNECT_STOPPED);
    cycle(3, 500);
    CHECK(Connect_Debug.turns[0] < 0 && Connect_Debug.turns[0] > -CONNECT_SCREW_TURNS);
    cycle(2, 25000);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(-1));
    printf("down first %.5f %.5f turns, %.3f %.3f deg\n", Connect_Debug.turns[0],
           Connect_Debug.turns[1], 360.0*Connect_Debug.turns[2], 360.0*Connect_Debug.turns[3]);
    cycle(3, 200);
    cycle(2, 3000);
    CHECK(Connect_Debug.first_sw2 == 2 && Connect_Debug.state == CONNECT_HOME && at(-1));
    cycle(1, 25000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(0));
    cycle(3, 200);
    cycle(1, 3000);
    CHECK(Connect_Debug.first_sw2 == 2 && Connect_Debug.state == CONNECT_EXTENDED && at(0));
    cycle(2, 4000);
    cycle(1, 9000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(0));
    /* 先下拨时，上电起点是上限。模拟两台丝杆越界。 */
    for (int j = 0; j < 4 && !Connect_Debug.fault; ++j) {
        pos[0] += 1800;
        pos[1] += 1800;
        cycle(1, 2);
    }
    CHECK(Connect_Debug.fault == CONNECT_TRAVEL_LIMIT && stopped());
    start();
    CHECK(Connect_Debug.first_sw2 == 1 && Connect_Debug.state == CONNECT_EXTENDING);
    CHECK(absolute(speed[0]-speed[1]) < 5 && absolute(speed[2]+speed[3]) < 5);
    printf("cruise rotor rpm %.2f %.2f %.2f %.2f\n",speed[0],speed[1],speed[2],speed[3]);
    CHECK(speed[0]>0 && speed[1]>0 && speed[2]<0 && speed[3]>0);
    cycle(1, 24000);
    printf("extended %.5f %.5f %.5f %.5f turns\n",Connect_Debug.turns[0],
           Connect_Debug.turns[1],Connect_Debug.turns[2],Connect_Debug.turns[3]);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    cycle(1, 20000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    /* 中档不自动回程，重复上档不增加行程。 */
    cycle(3, 2);
    CHECK(Connect_Debug.state == CONNECT_STOPPED && screws_stopped());
    cycle(3, 2000);
    CHECK(at(1) && screws_stopped());
    cycle(1, 1000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    cycle(2, 2000);
    CHECK(speed[0]<0 && speed[1]<0 && speed[2]>0 && speed[3]<0);
    CHECK(Connect_Debug.state == CONNECT_RETURNING);
    cycle(2, 30000);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    /* 正转中停下、续行，再下拨回程，中途停下后继续返回原点。 */
    start();
    cycle(3, 2);
    CHECK(Connect_Debug.state == CONNECT_STOPPED && screws_stopped());
    cycle(3, 1000);
    float paused = Connect_Debug.turns[0];
    CHECK(paused > 0 && paused < CONNECT_SCREW_TURNS && screws_stopped());
    cycle(1, 12);
    CHECK(stopped());
    cycle(1, 2000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDING && Connect_Debug.turns[0] > paused);
    cycle(2, 2);
    CHECK(stopped());
    cycle(2, 1000);
    CHECK(Connect_Debug.state == CONNECT_RETURNING);
    cycle(3, 2);
    CHECK(Connect_Debug.state == CONNECT_STOPPED && screws_stopped());
    cycle(3, 1000);
    CHECK(screws_stopped() && !at(0));
    cycle(2, 8500);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    /* 不经过中档直接切换方向，先停止旧指令。 */
    start();
    cycle(2, 1000);
    CHECK(Connect_Debug.state == CONNECT_RETURNING);
    cycle(1, 2);
    CHECK(stopped());
    cycle(1, 1200);
    CHECK(Connect_Debug.state == CONNECT_EXTENDING);
    cycle(2, 9000);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    printf("up, neutral, down, resume and reversal PASS\n");
    /* 中档锁定进入时的位置，外力拨动后产生反向力矩，丝杆始终撤流。 */
    Connect_Reset();
    frozen = 0;
    for (int j = 0; j < 4; ++j) { pos[j] = speed[j] = 0; s[j] = (connect_sample_t){0}; }
    cycle(3, 160);
    cycle(3, 2);
    pos[2] -= 200;
    pos[3] += 200;
    cycle(3, 2);
    CHECK(screws_stopped() && Connect_Debug.current[2] > 0 && Connect_Debug.current[3] < 0);
    cycle(3, 1000);
    CHECK(Connect_Debug.fault == CONNECT_OK && absolute(Connect_Debug.turns[2]) < 0.0002 &&
          absolute(Connect_Debug.turns[3]) < 0.0002 && screws_stopped());
    /* 保持时反馈丢失仍立即停掉所有电机。 */
    frozen = 4;
    cycle(3, 30);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_FEEDBACK_LOST);
    frozen = 0;
    Connect_Reset();
    for (int j = 0; j < 4; ++j) { pos[j] = speed[j] = 0; s[j] = (connect_sample_t){0}; }
    cycle(3, 160);
    cycle(3, 2);
    s[2].angle = (s[2].angle - 1200) & 8191;
    s[3].angle = (s[3].angle + 1200) & 8191;
    for (int j = 0; j < 800 && Connect_Debug.state != CONNECT_RACK_STOPPED; ++j) {
        ms += 2;
        for (int k = 0; k < 4; ++k) { ++s[k].count; s[k].rpm = 0; }
        Connect_Step(ms, 3, 1, s);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_OK &&
          Connect_Debug.state == CONNECT_RACK_STOPPED && Connect_Debug.rack_stop_id >= 3 &&
          Connect_Debug.rack_stop_sw2 == 3 && Connect_Debug.rack_stop_reason == CONNECT_STALL);
    pos[2] -= 1200;
    pos[3] += 1200;
    cycle(1, 100);
    CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED);
    cycle(3, 40);
    CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED);
    cycle(1, 100);
    CHECK(Connect_Debug.fault == CONNECT_OK && Connect_Debug.state == CONNECT_EXTENDING &&
          !stopped());
    /* 再次堵转仍停止；停机期间通信故障仍须锁存。 */
    cycle(3, 2);
    s[2].angle = (s[2].angle - 1200) & 8191;
    s[3].angle = (s[3].angle + 1200) & 8191;
    for (int j = 0; j < 800 && Connect_Debug.state != CONNECT_RACK_STOPPED &&
         Connect_Debug.fault == CONNECT_OK; ++j) {
        ms += 2;
        for (int k = 0; k < 4; ++k) { ++s[k].count; s[k].rpm = 0; }
        Connect_Step(ms, 3, 1, s);
    }
    CHECK(stopped() && Connect_Debug.state == CONNECT_RACK_STOPPED);
    Connect_Step(ms + 2, 3, 0, s);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_BUS_FAULT);
    start();
    cycle(3, 2);
    Connect_Step(ms + 2, 3, 0, s);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_BUS_FAULT);
    start();
    cycle(3, 2);
    cycle(0, 2);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_RC_LOST);
    printf("neutral hold and faults PASS\n");
    start();
    cycle(0, 4);
    cycle(1, 80);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_RC_LOST);
    start();
    frozen = 4;
    cycle(1, 30);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_FEEDBACK_LOST);
    start();
    Connect_Step(ms + 2, 1, 0, s);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_BUS_FAULT);
    start();
    for (int i = 0; i < 3; ++i) {
        pos[1] += 3500;
        cycle(1, 2);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_PAIR_ERROR);
    start();
    for (int i = 0; i < 300; ++i) {
        ms += 2;
        for (int j = 0; j < 4; ++j) { ++s[j].count; s[j].rpm = 0; }
        Connect_Step(ms, 1, 1, s);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_STALL);
    /* 复现双丝杆堵转：两路计数仍在增加，2006 也必须停机。 */
    Connect_Reset();
    for (int j = 0; j < 4; ++j) { speed[j] = 0; pos[j] = 0; }
    cycle(3, 160);
    int elapsed = 0;
    while (elapsed < 1000 && !Connect_Debug.fault) {
        cycle(1, 2);
        pos[0] = pos[1] = speed[0] = speed[1] = 0;
        elapsed += 2;
    }
    CHECK(Connect_Debug.fault == CONNECT_STALL && Connect_Debug.fault_id == 1);
    CHECK(elapsed < 400 && stopped());
    printf("two stalled screws: zero-current command after %d ms, simulated gear %.3f deg\n",
           elapsed, Connect_Debug.turns[2]*360.0);
    cycle(1, 1000);
    CHECK(stopped());
    /* 两个丝杆上电均断线，只接两台 2006 不能启动。 */
    Connect_Reset();
    frozen = 3;
    s[0].count = s[1].count = 0;
    cycle(3, 500);
    cycle(1, 2000);
    CHECK(stopped() && Connect_Debug.online_mask == 12);
    /* 模拟两组都在运动，但丝杆严重落后。 */
    start();
    for (int j = 0; j < 400; ++j) {
        ms += 2;
        for (int k = 0; k < 4; ++k) {
            ++s[k].count;
            s[k].angle = (s[k].angle + (k == 2 ? -1 : 1) * (k < 2 ? 12 : 16)) & 8191;
        }
        Connect_Step(ms, 1, 1, s);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_TRACKING_ERROR);
    start();
    cycle(1, 24000);
    for (int j = 0; j < 8; ++j) {
        ms += 2;
        for (int k = 0; k < 4; ++k) {
            ++s[k].count;
            if (k >= 2) s[k].angle = (s[k].angle + (k & 1 ? 500 : -500)) & 8191;
        }
        Connect_Step(ms, 1, 1, s);
    }
    CHECK(stopped() && Connect_Debug.fault == CONNECT_TRAVEL_LIMIT);
    start();
    cycle(3, 1900);
    cycle(1, 25500);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    start();
    s[1].length = 4;
    ++s[1].count;
    Connect_Step(ms + 2, 1, 1, s);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_FEEDBACK_LOST);
    start();
    s[2].rpm = 800;
    ++s[2].count;
    Connect_Step(ms + 2, 1, 1, s);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_OVERSPEED);
    start();
    Connect_Fail(CONNECT_TX_FAILED);
    cycle(1, 500);
    CHECK(stopped() && Connect_Debug.fault == CONNECT_TX_FAILED);
    CHECK(rack_cycle(0, 0.003, 0) == 0);
    CHECK(rack_cycle(1000, 0.003, 0) == 0);
    CHECK(rack_cycle(3000, 0.003, 1) == 0);
    CHECK(uneven_rack(3, 300) == 0);
    CHECK(uneven_rack(3, 1000) == 0);
    CHECK(uneven_rack(4, 1000) == 0);
    printf("PASS\n");
    return 0;
}
