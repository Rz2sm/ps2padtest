/* PS2 controller tester: both ports, buttons, pressure, sticks, rumble */
#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <stdio.h>
#include <string.h>
#include <debug.h>
#include <graph.h>
#include <libpad.h>

static char padBuf[2][256] __attribute__((aligned(64)));

typedef struct {
    int ready, rumble, pressure;
    int min[4], max[4];   /* LX LY RX RY */
} Pad;
static Pad pads[2];

static void reset_range(Pad *p)
{
    int i;
    for (i = 0; i < 4; i++) { p->min[i] = 255; p->max[i] = 0; }
}

static int connected(int port)
{
    int s = padGetState(port, 0);
    return s == PAD_STATE_STABLE || s == PAD_STATE_FINDCTP1;
}

static void wait_ready(int port)
{
    int i;
    for (i = 0; i < 120; i++) {   /* give up after about 2 s */
        graph_wait_vsync();
        if (padGetReqState(port, 0) != PAD_RSTAT_BUSY && connected(port))
            return;
    }
}

static void pad_setup(int port)
{
    Pad *p = &pads[port];
    char align[6] = {0, 1, 0xff, 0xff, 0xff, 0xff};
    int i, modes, dualshock = 0;

    p->rumble = p->pressure = 0;
    reset_range(p);
    wait_ready(port);

    modes = padInfoMode(port, 0, PAD_MODETABLE, -1);
    for (i = 0; i < modes; i++)
        if (padInfoMode(port, 0, PAD_MODETABLE, i) == PAD_TYPE_DUALSHOCK)
            dualshock = 1;

    if (dualshock) {
        padSetMainMode(port, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
        wait_ready(port);
        if (padInfoPressMode(port, 0)) {
            p->pressure = padEnterPressMode(port, 0);
            wait_ready(port);
        }
        if (padInfoAct(port, 0, -1, 0) > 0) {
            p->rumble = padSetActAlign(port, 0, align);
            wait_ready(port);
        }
    }
    p->ready = 1;
}

static void line(int row, const char *text)
{
    scr_setXY(0, row);
    scr_printf("%-70s", text);
}

#define B(mask, name) ((held & (mask)) ? "[" name "]" : " " name " ")

static void show(int port, int row)
{
    static const char *axis[4] = {"LX", "LY", "RX", "RY"};
    Pad *p = &pads[port];
    struct padButtonStatus s;
    char t[128];
    char motors[6] = {0, 0, 0, 0, 0, 0};
    unsigned int held;
    int i, v[4];

    if (!connected(port)) {
        p->ready = 0;
        snprintf(t, sizeof t, "PORT %d: no controller", port + 1);
        line(row, t);
        for (i = 1; i < 10; i++) line(row + i, "");
        return;
    }
    if (!p->ready) pad_setup(port);
    if (!padRead(port, 0, &s)) return;

    held = 0xffff ^ s.btns;
    snprintf(t, sizeof t, "PORT %d: id 0x%02X  pressure:%s  rumble:%s",
             port + 1, s.mode, p->pressure ? "yes" : "no",
             p->rumble ? "yes" : "no");
    line(row, t);

    snprintf(t, sizeof t, "%s%s%s%s  %s%s%s%s",
             B(PAD_UP, "UP"), B(PAD_DOWN, "DOWN"), B(PAD_LEFT, "LEFT"),
             B(PAD_RIGHT, "RIGHT"), B(PAD_TRIANGLE, "TRI"),
             B(PAD_CIRCLE, "CIR"), B(PAD_CROSS, "X"), B(PAD_SQUARE, "SQR"));
    line(row + 1, t);
    snprintf(t, sizeof t, "%s%s%s%s  %s%s%s%s",
             B(PAD_L1, "L1"), B(PAD_L2, "L2"), B(PAD_R1, "R1"),
             B(PAD_R2, "R2"), B(PAD_L3, "L3"), B(PAD_R3, "R3"),
             B(PAD_SELECT, "SELECT"), B(PAD_START, "START"));
    line(row + 2, t);

    /* high nibble 7 = analog with sticks */
    if ((s.mode >> 4) == 7) {
        v[0] = s.ljoy_h; v[1] = s.ljoy_v; v[2] = s.rjoy_h; v[3] = s.rjoy_v;
        for (i = 0; i < 4; i++) {
            if (v[i] < p->min[i]) p->min[i] = v[i];
            if (v[i] > p->max[i]) p->max[i] = v[i];
            snprintf(t, sizeof t, "%s %3d  offset %+4d  min %3d  max %3d",
                     axis[i], v[i], v[i] - 128, p->min[i], p->max[i]);
            line(row + 3 + i, t);
        }
    } else {
        line(row + 3, "Digital mode: no sticks");
        for (i = 4; i < 7; i++) line(row + i, "");
    }

    if (p->pressure) {
        snprintf(t, sizeof t, "UP %3d DN %3d LT %3d RT %3d TRI %3d CIR %3d",
                 s.up_p, s.down_p, s.left_p, s.right_p,
                 s.triangle_p, s.circle_p);
        line(row + 7, t);
        snprintf(t, sizeof t, "X %3d SQR %3d L1 %3d L2 %3d R1 %3d R2 %3d",
                 s.cross_p, s.square_p, s.l1_p, s.l2_p, s.r1_p, s.r2_p);
        line(row + 8, t);
    } else {
        line(row + 7, "");
        line(row + 8, "");
    }
    line(row + 9, "");

    if (p->rumble && padGetReqState(port, 0) != PAD_RSTAT_BUSY) {
        if (held & PAD_SELECT) {
            motors[0] = (held & PAD_L1) ? 1 : 0;      /* small: on/off */
            motors[1] = (held & PAD_R1) ? 0xff : 0;   /* large */
        }
        padSetActDirect(port, 0, motors);
    }
    if ((held & PAD_SELECT) && (held & PAD_START)) reset_range(p);
}

int main(void)
{
    int port;

    SifInitRpc(0);
    init_scr();
    if (SifLoadModule("rom0:SIO2MAN", 0, NULL) < 0 ||
        SifLoadModule("rom0:PADMAN", 0, NULL) < 0) {
        scr_printf("Could not load pad modules\n");
        SleepThread();
    }
    padInit(0);
    for (port = 0; port < 2; port++) {
        if (!padPortOpen(port, 0, padBuf[port])) {
            scr_printf("Could not open port %d\n", port + 1);
            SleepThread();
        }
        reset_range(&pads[port]);
    }
    scr_clear();

    for (;;) {
        graph_wait_vsync();
        line(0, "SELECT+L1/R1: rumble   SELECT+START: reset stick ranges");
        show(0, 2);
        show(1, 13);
    }
    return 0;
}
