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
        double goal = fraction * (i < 2 ? 8.0 : 0.5);
        if (absolute(Connect_Debug.turns[i] - goal) > 0.0025) return 0;
    }
    return 1;
}

int main(void)
{
    Connect_Reset();
    cycle(1, 500);
    CHECK(Connect_Debug.state == CONNECT_WAIT_MIDDLE && stopped());
    cycle(3, 150);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    cycle(1, 12);
    cycle(3, 60);
    CHECK(Connect_Debug.state == CONNECT_HOME && stopped());
    start();
    CHECK(Connect_Debug.state == CONNECT_EXTENDING);
    CHECK(absolute(speed[0]-speed[1]) < 5 && absolute(speed[2]-speed[3]) < 5);
    printf("cruise rotor rpm %.2f %.2f %.2f %.2f\n",speed[0],speed[1],speed[2],speed[3]);
    cycle(3, 100);
    CHECK(Connect_Debug.state == CONNECT_EXTENDING);
    cycle(1, 100);
    CHECK(Connect_Debug.state == CONNECT_EXTENDING);
    cycle(2, 300);
    CHECK(Connect_Debug.state == CONNECT_EXTENDING && !stopped());
    cycle(1, 200);
    CHECK(Connect_Debug.state == CONNECT_EXTENDING);
    cycle(1, 24000);
    printf("extended %.5f %.5f %.5f %.5f turns\n",Connect_Debug.turns[0],
           Connect_Debug.turns[1],Connect_Debug.turns[2],Connect_Debug.turns[3]);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    cycle(1, 20000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    cycle(3, 100);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    cycle(1, 2000);
    CHECK(speed[0]<0 && speed[1]<0 && speed[2]<0 && speed[3]<0);
    CHECK(Connect_Debug.state == CONNECT_RETURNING);
    cycle(3, 100);
    cycle(1, 100);
    CHECK(Connect_Debug.state == CONNECT_RETURNING);
    cycle(2, 25000);
    printf("home %.5f %.5f %.5f %.5f turns\n",Connect_Debug.turns[0],
           Connect_Debug.turns[1],Connect_Debug.turns[2],Connect_Debug.turns[3]);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    for (int i = 0; i < 10; ++i) {
        cycle(2, 100);
        CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
    }
    cycle(1, 4500);
    cycle(3, 100);
    cycle(1, 22000);
    CHECK(Connect_Debug.state == CONNECT_EXTENDED && at(1));
    cycle(3, 100);
    cycle(1, 25000);
    CHECK(Connect_Debug.state == CONNECT_HOME && at(0));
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
            s[k].angle = (s[k].angle + (k < 2 ? 12 : 16)) & 8191;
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
            if (k >= 2) s[k].angle = (s[k].angle + 500) & 8191;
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
    printf("PASS\n");
    return 0;
}
