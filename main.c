/* PS2 controller tester: guided test with a 3D model (gsKit) */
#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <gsKit.h>
#include <dmaKit.h>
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
        gsKit_vsync_wait();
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

static GSGLOBAL *gs;
#define RGB(r, g, b) GS_SETREG_RGBAQ(r, g, b, 0x80, 0x00)
#define WHITE RGB(240, 244, 255)
#define YELLOW RGB(255, 225, 80)

static void rect(int x, int y, int w, int h, u64 c)
{
    gsKit_prim_sprite(gs, x, y, x + w, y + h, 65535, c);
}

/* 5x7 font: 7 rows per glyph, bit 4 = left pixel */
static const char chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ:+-/.";
static const unsigned char font[][7] = {
 {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{30,1,1,14,1,1,30},
 {2,6,10,18,31,2,2},{31,16,30,1,1,17,14},{6,8,16,30,17,17,14},{31,1,2,4,8,8,8},
 {14,17,17,14,17,17,14},{14,17,17,15,1,2,12},
 {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{14,17,16,16,16,17,14},{28,18,17,17,17,18,28},
 {31,16,16,30,16,16,31},{31,16,16,30,16,16,16},{14,17,16,23,17,17,15},{17,17,17,31,17,17,17},
 {14,4,4,4,4,4,14},{7,2,2,2,2,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
 {17,27,21,21,17,17,17},{17,17,25,21,19,17,17},{14,17,17,17,17,17,14},{30,17,17,30,16,16,16},
 {14,17,17,17,21,18,13},{30,17,17,30,20,18,17},{15,16,16,14,1,1,30},{31,4,4,4,4,4,4},
 {17,17,17,17,17,17,14},{17,17,17,17,17,10,4},{17,17,17,21,21,21,10},{17,17,10,4,10,17,17},
 {17,17,17,10,4,4,4},{31,1,2,4,8,16,31},
 {0,12,12,0,12,12,0},{0,4,4,31,4,4,0},{0,0,0,31,0,0,0},{1,1,2,4,8,16,16},{0,0,0,0,0,12,12}
};

static void text(int x, int y, int s, u64 c, const char *str)
{
    for (; *str; str++, x += 6 * s) {
        const char *g = strchr(chars, *str);
        int row, col, end;
        if (!g) continue;
        for (row = 0; row < 7; row++) {
            unsigned bits = font[g - chars][row];
            for (col = 0; col < 5; col = end + 1) {
                for (end = col; end < 5 && (bits & (16 >> end)); end++) ;
                if (end > col)
                    rect(x + col * s, y + row * s, (end - col) * s, s, c);
            }
        }
    }
}

/* ---------- 3D model ---------- */
typedef struct { float x, y, z; } V3;
typedef struct { V3 p[3], n[3]; unsigned char part; } Face;

/* part numbers: 0-15 match the pad button bits */
enum { P_SELECT, P_L3, P_R3, P_START, P_UP, P_RIGHT, P_DOWN, P_LEFT,
       P_L2, P_R2, P_L1, P_R1, P_TRI, P_CIR, P_CROSS, P_SQR,
       P_BODY, P_SOCKET, P_SYM_T, P_SYM_O, P_SYM_X, P_SYM_S, P_ARROW, P_MODE, P_LED, P_COUNT };

#define MAXF 5000
static Face faces[MAXF];
static int nfaces;

static V3 v3(float x, float y, float z) { V3 v = {x, y, z}; return v; }

static void add(int part, V3 a, V3 b, V3 c, V3 na, V3 nb, V3 nc)
{
    Face *f;
    if (nfaces >= MAXF) return;
    f = &faces[nfaces++];
    f->part = part;
    f->p[0] = a; f->p[1] = b; f->p[2] = c;
    f->n[0] = na; f->n[1] = nb; f->n[2] = nc;
}

static float cross2(const float *a, const float *b, const float *c)
{
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

/* fill a counter-clockwise polygon by ear clipping */
static void cap(int part, float pt[][2], int n, float z, float nz)
{
    int idx[200], left = n, i, k, guard = 0;
    V3 nm = v3(0, 0, nz);
    for (i = 0; i < n; i++) idx[i] = i;
    i = 0;
    while (left > 2 && guard++ < 4000) {
        float *a = pt[idx[(i + left - 1) % left]];
        float *b = pt[idx[i % left]];
        float *c = pt[idx[(i + 1) % left]];
        int ear = cross2(a, b, c) > 0.001f;
        for (k = 0; ear && k < left; k++) {
            float *p = pt[idx[k]];
            if (p != a && p != b && p != c && cross2(a, b, p) >= 0 &&
                cross2(b, c, p) >= 0 && cross2(c, a, p) >= 0) ear = 0;
        }
        if (ear) {
            add(part, v3(a[0], a[1], z), v3(b[0], b[1], z), v3(c[0], c[1], z),
                nm, nm, nm);
            for (k = i % left; k < left - 1; k++) idx[k] = idx[k + 1];
            left--;
        } else i++;
        i %= left;
    }
}

static void quad(int part, V3 a, V3 b, V3 c, V3 d, V3 na, V3 nb, V3 nc, V3 nd)
{
    add(part, a, b, c, na, nb, nc);
    add(part, a, c, d, na, nc, nd);
}

/* solid with rounded edges from an outline (counter-clockwise), z0 to z1 */
static void solid(int part, float pt[][2], int n, float z0, float z1, float bev)
{
    float in[200][2], nx[200], ny[200];
    int i;
    for (i = 0; i < n; i++) {
        float *a = pt[(i + n - 1) % n], *b = pt[(i + 1) % n];
        float dx = b[0] - a[0], dy = b[1] - a[1], l = sqrtf(dx * dx + dy * dy);
        nx[i] = dy / l; ny[i] = -dx / l;
        in[i][0] = pt[i][0] - nx[i] * bev;
        in[i][1] = pt[i][1] - ny[i] * bev;
    }
    for (i = 0; i < n; i++) {
        int j = (i + 1) % n;
        V3 si = v3(nx[i], ny[i], 0), sj = v3(nx[j], ny[j], 0);
        V3 f = v3(0, 0, 1), k = v3(0, 0, -1);
        quad(part, v3(pt[i][0], pt[i][1], z1 - bev), v3(pt[j][0], pt[j][1], z1 - bev),
             v3(in[j][0], in[j][1], z1), v3(in[i][0], in[i][1], z1), si, sj, f, f);
        quad(part, v3(pt[i][0], pt[i][1], z0 + bev), v3(pt[j][0], pt[j][1], z0 + bev),
             v3(pt[j][0], pt[j][1], z1 - bev), v3(pt[i][0], pt[i][1], z1 - bev),
             si, sj, sj, si);
        quad(part, v3(in[i][0], in[i][1], z0), v3(in[j][0], in[j][1], z0),
             v3(pt[j][0], pt[j][1], z0 + bev), v3(pt[i][0], pt[i][1], z0 + bev),
             k, k, sj, si);
    }
    cap(part, in, n, z1, 1);
    cap(part, in, n, z0, -1);
}

static void round_part(int part, float cx, float cy, float r, float z0,
                       float z1, int seg)
{
    float p[48][2];
    int i;
    for (i = 0; i < seg; i++) {
        float a = i * 6.2831853f / seg;
        p[i][0] = cx + r * cosf(a); p[i][1] = cy + r * sinf(a);
    }
    solid(part, p, seg, z0, z1, r * 0.22f);
}

static void box(int part, float cx, float cy, float w, float h, float z0,
                float z1, float bev)
{
    float p[4][2] = {{cx - w, cy - h}, {cx + w, cy - h},
                     {cx + w, cy + h}, {cx - w, cy + h}};
    solid(part, p, 4, z0, z1, bev);
}

/* thin flat stroke, used for the button symbols */
static void stroke(int part, float x1, float y1, float x2, float y2, float z)
{
    float dx = x2 - x1, dy = y2 - y1, l = sqrtf(dx * dx + dy * dy);
    float px = -dy / l * 1.7f, py = dx / l * 1.7f;
    V3 n = v3(0, 0, 1);
    quad(part, v3(x1 - px, y1 - py, z), v3(x2 - px, y2 - py, z),
         v3(x2 + px, y2 + py, z), v3(x1 + px, y1 + py, z), n, n, n, n);
}

static void dpad(int part, int dx, int dy)
{
    static const float s[5][2] = {{8, 0}, {20, -11}, {36, -11}, {36, 11}, {20, 11}};
    float p[5][2];
    int i;
    for (i = 0; i < 5; i++) {   /* rotate the arrow into its direction */
        p[i][0] = -104 + s[i][0] * dx - s[i][1] * dy;
        p[i][1] = 28 + s[i][0] * dy + s[i][1] * dx;
    }
    solid(part, p, 5, 20, 40, 3);
}

static void build_model(void)
{
    /* right half of the body outline, top centre to bottom centre */
    static const float h[][2] = {
        {0, 80}, {45, 80}, {72, 94}, {118, 100}, {158, 82}, {180, 42},
        {196, -30}, {204, -96}, {186, -130}, {156, -126}, {128, -92},
        {100, -58}, {60, -66}, {24, -48}, {0, -48}};
    const int hn = sizeof h / sizeof h[0];
    float ctl[40][2], out[200][2];
    int n = 0, m = 0, i, s;

    for (i = hn - 1; i >= 0; i--) {                 /* bottom to top, right */
        ctl[n][0] = h[i][0]; ctl[n][1] = h[i][1]; n++;
    }
    for (i = 1; i < hn - 1; i++) {                  /* top to bottom, left */
        ctl[n][0] = -h[i][0]; ctl[n][1] = h[i][1]; n++;
    }
    for (i = 0; i < n; i++)                         /* Catmull-Rom smoothing */
        for (s = 0; s < 4; s++) {
            float t = s / 4.0f, t2 = t * t, t3 = t2 * t;
            int a;
            for (a = 0; a < 2; a++) {
                float p0 = ctl[(i + n - 1) % n][a], p1 = ctl[i][a];
                float p2 = ctl[(i + 1) % n][a], p3 = ctl[(i + 2) % n][a];
                out[m][a] = 0.5f * (2 * p1 + (p2 - p0) * t +
                    (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 +
                    (3 * p1 - p0 - 3 * p2 + p3) * t3);
            }
            m++;
        }
    solid(P_BODY, out, m, -28, 28, 11);

    dpad(P_UP, 0, 1); dpad(P_DOWN, 0, -1); dpad(P_LEFT, -1, 0); dpad(P_RIGHT, 1, 0);

    round_part(P_TRI, 104, 60, 14, 20, 40, 24);
    round_part(P_CIR, 136, 28, 14, 20, 40, 24);
    round_part(P_CROSS, 104, -4, 14, 20, 40, 24);
    round_part(P_SQR, 72, 28, 14, 20, 40, 24);
    stroke(P_SYM_T, 96, 56, 112, 56, 41); stroke(P_SYM_T, 112, 56, 104, 69, 41);
    stroke(P_SYM_T, 104, 69, 96, 56, 41);
    for (i = 0; i < 16; i++) {
        float a = i * 6.2831853f / 16, b = (i + 1) * 6.2831853f / 16;
        stroke(P_SYM_O, 136 + 7 * cosf(a), 28 + 7 * sinf(a),
               136 + 7 * cosf(b), 28 + 7 * sinf(b), 41);
    }
    stroke(P_SYM_X, 98, -10, 110, 2, 41); stroke(P_SYM_X, 98, 2, 110, -10, 41);
    stroke(P_SYM_S, 66, 22, 78, 22, 41); stroke(P_SYM_S, 78, 22, 78, 34, 41);
    stroke(P_SYM_S, 78, 34, 66, 34, 41); stroke(P_SYM_S, 66, 34, 66, 22, 41);

    box(P_MODE, 0, -2, 10, 6, 20, 34, 3);
    box(P_LED, 0, -21, 7, 4, 20, 31, 1);

    box(P_SELECT, -24, 28, 13, 7, 20, 35, 3);
    {
        float st[3][2] = {{14, 18}, {40, 28}, {14, 38}};
        solid(P_START, st, 3, 20, 35, 2);
    }

    round_part(P_SOCKET, -50, -20, 35, 18, 31, 32);
    round_part(P_SOCKET, 50, -20, 35, 18, 31, 32);
    round_part(P_L3, -50, -20, 25, 34, 50, 32);
    round_part(P_R3, 50, -20, 25, 34, 50, 32);

    box(P_L1, -112, 104, 32, 9, -2, 22, 6);
    box(P_R1, 112, 104, 32, 9, -2, 22, 6);
    box(P_L2, -112, 100, 32, 13, -34, -8, 7);
    box(P_R2, 112, 100, 32, 13, -34, -8, 7);
}

/* ---------- drawing ---------- */
typedef struct { float x[3], y[3], depth; int z[3]; u64 c[3]; } Tri;
static Tri tris[MAXF];

static int farther(const void *a, const void *b)
{
    float d = ((const Tri *)a)->depth - ((const Tri *)b)->depth;
    return d < 0 ? -1 : d > 0;
}

typedef struct {
    float pitch, yaw;
    unsigned int held, want;        /* button bit masks */
    int stick[4];
    int arrow_stick, arrow_x, arrow_y;   /* stick 0 or 1, -1 = no arrow */
    int pulse, led, mode_want;
} View;

static void draw_model(const View *v)
{
    float cp = cosf(v->pitch), sp = sinf(v->pitch);
    float cy = cosf(v->yaw), sy = sinf(v->yaw);
    float mx = gs->Width / 2, my = gs->Height / 2 - 26;
    int i, k, n = 0;

    for (i = 0; i < nfaces; i++) {
        Face *f = &faces[i];
        Tri *t = &tris[n];
        int part = f->part, r = 62, g = 70, b = 88, down = 0;
        float ox = 0, oy = 0, oz = 0, area;

        if (part == P_BODY) { r = 150; g = 160; b = 182; }
        else if (part == P_SOCKET) { r = 38; g = 42; b = 54; }
        else if (part == P_SYM_T) { r = 60; g = 230; b = 160; }
        else if (part == P_SYM_O) { r = 255; g = 105; b = 115; }
        else if (part == P_SYM_X) { r = 130; g = 170; b = 255; }
        else if (part == P_SYM_S) { r = 250; g = 140; b = 215; }
        if (part == P_MODE && v->mode_want && (v->pulse & 16)) {
            r = 255; g = 205; b = 30;
        }
        if (part == P_LED) {
            r = v->led ? 255 : 80; g = v->led ? 50 : 30; b = v->led ? 40 : 30;
        }
        if (part < 16) {
            down = (v->held >> part) & 1;
            if (down) { r = 255; g = 48; b = 40; }
            else if (((v->want >> part) & 1) && (v->pulse & 16)) {
                r = 255; g = 205; b = 30;
            }
        } else if (part >= P_SYM_T && part <= P_SYM_S) {
            down = (v->held >> (P_TRI + part - P_SYM_T)) & 1;
            if (down) { r = g = b = 255; }
        }
        if (down) {
            if (part == P_L1 || part == P_R1 || part == P_L2 || part == P_R2)
                oy = -6;
            else oz = -6;
        }
        if (part == P_L3 || part == P_R3) {
            int s = part == P_R3;
            ox = (v->stick[s * 2] - 128) * 13 / 128.0f;
            oy = -(v->stick[s * 2 + 1] - 128) * 13 / 128.0f;
        }

        for (k = 0; k < 3; k++) {
            float x = f->p[k].x + ox, y = f->p[k].y + oy, z = f->p[k].z + oz;
            float y1 = y * cp - z * sp, z1 = y * sp + z * cp;   /* pitch */
            float x2 = x * cy + z1 * sy, z2 = z1 * cy - x * sy; /* yaw */
            float q = 800.0f / (800.0f - z2) * 1.17f;
            float ny1 = f->n[k].y * cp - f->n[k].z * sp;
            float nz1 = f->n[k].y * sp + f->n[k].z * cp;
            float nx2 = f->n[k].x * cy + nz1 * sy;
            float nz2 = nz1 * cy - f->n[k].x * sy;
            float d = -0.35f * nx2 + 0.55f * ny1 + 0.76f * nz2;  /* light */
            float lit, spec;
            int cr, cg, cb;
            if (d < 0) d = 0;
            spec = d * d; spec *= spec; spec *= spec; spec *= 70;
            lit = 0.34f + 0.68f * d + (part == P_BODY ? y * 0.0009f : 0);
            cr = r * lit + spec; cg = g * lit + spec; cb = b * lit + spec;
            if (cr > 255) cr = 255;
            if (cg > 255) cg = 255;
            if (cb > 255) cb = 255;
            t->x[k] = mx + x2 * q;
            t->y[k] = my - y1 * q;
            t->z[k] = (int)(32000 + z2 * 100);
            t->c[k] = RGB(cr, cg, cb);
        }
        area = (t->x[1] - t->x[0]) * (t->y[2] - t->y[0]) -
               (t->y[1] - t->y[0]) * (t->x[2] - t->x[0]);
        if (area >= 0) continue;            /* facing away */
        t->depth = (float)t->z[0] + t->z[1] + t->z[2];
        n++;
    }
    qsort(tris, n, sizeof(Tri), farther);
    for (i = 0; i < n; i++) {
        Tri *t = &tris[i];
        gsKit_prim_triangle_gouraud_3d(gs, t->x[0], t->y[0], t->z[0],
            t->x[1], t->y[1], t->z[1], t->x[2], t->y[2], t->z[2],
            t->c[0], t->c[1], t->c[2]);
    }

    if (v->arrow_stick >= 0) {              /* green direction arrow */
        float cx = (v->arrow_stick ? 50 : -50), ay = v->arrow_x, by = v->arrow_y;
        float bob = 8 + (v->pulse % 30) / 3.0f;
        float px[3], py[3];
        px[0] = cx + ay * (32 + bob);  py[0] = -20 + by * (32 + bob);
        px[1] = cx + ay * bob - by * 15; py[1] = -20 + by * bob + ay * 15;
        px[2] = cx + ay * bob + by * 15; py[2] = -20 + by * bob - ay * 15;
        for (k = 0; k < 3; k++) {
            float q = 800.0f / (800.0f - 60) * 1.17f;
            px[k] = mx + px[k] * q;
            py[k] = my - py[k] * q;
        }
        gsKit_prim_triangle_gouraud_3d(gs, px[0], py[0], 65000, px[1], py[1],
            65000, px[2], py[2], 65000, RGB(190, 255, 120),
            RGB(40, 200, 60), RGB(40, 200, 60));
    }
}

static void background(int state)   /* 0 testing, 1 pass, 2 fail */
{
    static const unsigned char c[3][6] = {
        {30, 105, 235, 8, 30, 110}, {110, 220, 60, 20, 110, 30},
        {220, 70, 60, 100, 15, 25}};
    float w = gs->Width, h = gs->Height;
    u64 top = RGB(c[state][0], c[state][1], c[state][2]);
    u64 bot = RGB(c[state][3], c[state][4], c[state][5]);
    gsKit_clear(gs, bot);
    gsKit_prim_triangle_gouraud_3d(gs, 0, 0, 0, w, 0, 0, 0, h, 0, top, top, bot);
    gsKit_prim_triangle_gouraud_3d(gs, w, 0, 0, w, h, 0, 0, h, 0, top, bot, bot);
}

/* ---------- test sequence ---------- */
enum { T_BUTTON, T_STICK, T_MOTOR, T_MODE };
typedef struct { const char *name; int type; unsigned int mask; int a, x, y; } Step;
#define BIT(p) (1u << (p))
#define BTN(n, m) {n, T_BUTTON, m, 0, 0, 0}
#define STK(n, s, x, y) {n, T_STICK, 0, s, x, y}

static const Step steps[] = {
    {"PRESS ANALOG: LIGHT OFF", T_MODE, 0, 4, 0, 0},
    {"PRESS ANALOG: LIGHT ON", T_MODE, 0, 7, 0, 0},
    BTN("UP", BIT(P_UP)), BTN("LEFT", BIT(P_LEFT)),
    BTN("DOWN", BIT(P_DOWN)), BTN("RIGHT", BIT(P_RIGHT)),
    BTN("UP + LEFT", BIT(P_UP) | BIT(P_LEFT)),
    BTN("DOWN + LEFT", BIT(P_DOWN) | BIT(P_LEFT)),
    BTN("DOWN + RIGHT", BIT(P_DOWN) | BIT(P_RIGHT)),
    BTN("UP + RIGHT", BIT(P_UP) | BIT(P_RIGHT)),
    BTN("SELECT", BIT(P_SELECT)), BTN("START", BIT(P_START)),
    BTN("SQUARE", BIT(P_SQR)), BTN("CROSS", BIT(P_CROSS)),
    BTN("CIRCLE", BIT(P_CIR)), BTN("TRIANGLE", BIT(P_TRI)),
    BTN("R1", BIT(P_R1)), BTN("R2", BIT(P_R2)),
    BTN("L1", BIT(P_L1)), BTN("L2", BIT(P_L2)),
    BTN("L3 - CLICK LEFT STICK", BIT(P_L3)),
    STK("LEFT STICK UP", 0, 0, 1), STK("LEFT STICK LEFT", 0, -1, 0),
    STK("LEFT STICK DOWN", 0, 0, -1), STK("LEFT STICK RIGHT", 0, 1, 0),
    BTN("R3 - CLICK RIGHT STICK", BIT(P_R3)),
    STK("RIGHT STICK UP", 1, 0, 1), STK("RIGHT STICK LEFT", 1, -1, 0),
    STK("RIGHT STICK DOWN", 1, 0, -1), STK("RIGHT STICK RIGHT", 1, 1, 0),
    {"SMALL MOTOR", T_MOTOR, 0, 0, 0, 0}, {"BIG MOTOR", T_MOTOR, 0, 1, 0, 0},
};
#define NSTEPS ((int)(sizeof steps / sizeof steps[0]))

static int port = -1, step, done_wait, skip_hold, nfail;
static int failed[64];
static float pitch;

static void centred(int y, int s, u64 c, const char *str)
{
    text((gs->Width - (int)strlen(str) * 6 * s) / 2, y, s, c, str);
}

static void unlock_mode(int p)
{
    padSetMainMode(p, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_UNLOCK);
    wait_ready(p);
}

#define SHOULDERS (BIT(P_L1) | BIT(P_L2) | BIT(P_R1) | BIT(P_R2))
#define SEL_START (BIT(P_SELECT) | BIT(P_START))

static int free_mode, kind, realign, restart_hold;
static unsigned int prev_held;
static int wait_release;

static void new_test(void)
{
    step = done_wait = skip_hold = nfail = 0;
    free_mode = restart_hold = realign = 0;
    kind = 7;
    wait_release = 1;   /* let go of SELECT+START first */
    prev_held = 0xffff;     /* ignore buttons that are already down */
}

static void frame(int tick)
{
    View v;
    struct padButtonStatus s;
    char t[64], motors[6] = {0, 0, 0, 0, 0, 0};
    char align[6] = {0, 1, 0xff, 0xff, 0xff, 0xff};
    unsigned int held = 0, pressed;
    const Step *st = NULL;
    int i, got = 0, read_ok = 0, switched = 0, bottom = gs->Height - 92;
    float goal = 0;

    memset(&s, 0, sizeof s);
    memset(&v, 0, sizeof v);
    v.arrow_stick = -1;
    v.pulse = tick;
    for (i = 0; i < 4; i++) v.stick[i] = 128;

    /* only a real unplug ends the session: a mode change is briefly busy */
    if (port >= 0 && padGetState(port, 0) == PAD_STATE_DISCONN) port = -1;
    if (port < 0) {
        for (i = 0; i < 2; i++)
            if (connected(i)) {
                port = i;
                pad_setup(i);
                unlock_mode(i);     /* let the ANALOG button work */
                new_test();
                break;
            }
    }

    if (port >= 0 && connected(port) && padRead(port, 0, &s)) {
        read_ok = 1;
        held = 0xffff ^ s.btns;
        if ((s.mode >> 4) == 7) {
            v.stick[0] = s.ljoy_h; v.stick[1] = s.ljoy_v;
            v.stick[2] = s.rjoy_h; v.stick[3] = s.rjoy_v;
        }
        if ((s.mode >> 4) != kind) {        /* ANALOG was pressed */
            kind = s.mode >> 4;
            switched = realign = 1;
        }
    }
    pressed = read_ok ? held & ~prev_held : 0;
    if (read_ok) prev_held = held;
    v.held = held;
    v.led = port >= 0 && kind == 7;

    if (port >= 0 && !free_mode && step < NSTEPS) {
        st = &steps[step];
        if (wait_release) {
            if (read_ok && !held) wait_release = 0;
        } else if (done_wait) {
            /* wait until everything is released, then go on. A stuck button
               must not freeze the test, so move on anyway after 5 s */
            int centre = 1;
            for (i = 0; i < 4; i++)
                if (abs(v.stick[i] - 128) > 50) centre = 0;
            if (++done_wait > 20 && ((!held && centre) || done_wait > 300)) {
                /* a dead ANALOG button fails both light steps at once */
                if (st->type == T_MODE && st->a == 4 && nfail &&
                    failed[nfail - 1] == step) step++;
                step++; done_wait = skip_hold = 0;
            }
        } else if (read_ok) {
            unsigned int wanted = st->mask, ignore = SEL_START;
            if (st->type == T_MODE) {
                v.mode_want = 1;
                got = kind == st->a;
            } else if (st->type == T_BUTTON) {
                v.want = st->mask;
                got = (held & st->mask) == st->mask;
            } else if (st->type == T_STICK) {
                int ax = v.stick[st->a * 2] - 128;
                int ay = v.stick[st->a * 2 + 1] - 128;
                v.arrow_stick = st->a; v.arrow_x = st->x; v.arrow_y = st->y;
                got = st->x ? ax * st->x > 100 : -ay * st->y > 100;
                ignore |= BIT(P_L3) | BIT(P_R3);    /* easy to click */
            } else {
                if (st->a == 0) motors[0] = (tick / 30) & 1;
                else motors[1] = ((tick / 30) & 1) ? 0xd0 : 0;
                got = (pressed & BIT(P_CIR)) != 0;
                wanted = BIT(P_CIR) | BIT(P_CROSS);
                if (pressed & BIT(P_CROSS)) {
                    failed[nfail++] = step; done_wait = 1;
                }
            }

            if (got && !done_wait) done_wait = 1;
            if (!done_wait) {
                /* wrong button or ANALOG: go to free mode */
                if ((pressed & ~wanted & ~ignore) ||
                    (switched && st->type != T_MODE))
                    free_mode = 1;
                /* SELECT / START: a tap is wrong, holding 3 s skips */
                if (held & SEL_START & ~wanted) {
                    if (++skip_hold > 180) {
                        failed[nfail++] = step; done_wait = 1; free_mode = 0;
                    }
                } else {
                    if (skip_hold > 0) free_mode = 1;
                    skip_hold = 0;
                }
            }
            if (st->type == T_BUTTON && (st->mask & SHOULDERS))
                goal = 1.18f;                       /* turn to show the top */
        }
    }

    if (port >= 0 && !free_mode && step >= NSTEPS && pressed) free_mode = 1;

    if (port >= 0 && free_mode) {
        if (held & SHOULDERS) goal = 1.18f;
        if (held & BIT(P_SELECT)) {
            motors[0] = (held & BIT(P_L1)) ? 1 : 0;
            motors[1] = (held & BIT(P_R1)) ? 0xff : 0;
        }
        if ((held & SEL_START) == SEL_START) {
            if (++restart_hold > 120) {
                new_test();
                if (kind != 7) kind = s.mode >> 4;
            }
        } else restart_hold = 0;
    }

    if (port >= 0 && pads[port].rumble &&
        padGetReqState(port, 0) != PAD_RSTAT_BUSY && connected(port)) {
        if (realign) {          /* motors need this again after ANALOG */
            padSetActAlign(port, 0, align);
            realign = 0;
        } else padSetActDirect(port, 0, motors);
    }

    pitch += (goal - pitch) * 0.12f;
    v.pitch = pitch - 0.16f;        /* fixed viewing angle, no swaying */
    v.yaw = 0;

    background(port >= 0 && !free_mode && step >= NSTEPS ?
               (nfail ? 2 : 1) : 0);
    draw_model(&v);

    text(34, 30, 2, WHITE, "PS2 PAD TEST");
    if (port < 0) {
        centred(bottom + 20, 3, WHITE, "WAITING CONNECT");
        return;
    }
    snprintf(t, sizeof t, "PORT %d  ID %02X", port + 1, s.mode);
    text(gs->Width - 34 - (int)strlen(t) * 12, 30, 2, WHITE, t);

    if (free_mode) {
        centred(bottom, 3, YELLOW, "FREE MODE");
        if (kind == 7) {
            snprintf(t, sizeof t, "L %3d %3d   R %3d %3d", v.stick[0],
                     v.stick[1], v.stick[2], v.stick[3]);
            centred(bottom + 28, 2, WHITE, t);
        } else centred(bottom + 28, 2, WHITE, "ANALOG OFF");
        centred(bottom + 50, 1, WHITE, "SELECT+L1 OR R1: RUMBLE");
        centred(bottom + 64, 1, WHITE,
                "HOLD SELECT+START: BACK TO GUIDED TEST");
        return;
    }

    if (step >= NSTEPS) {
        centred(bottom, 3, WHITE, nfail ? "CHECK THESE PARTS" : "ALL OK");
        for (i = 0; i < nfail && i < 4; i++)
            centred(bottom + 28 + i * 13, 1, YELLOW, steps[failed[i]].name);
        if (nfail > 4) {
            snprintf(t, sizeof t, "AND %d MORE", nfail - 4);
            text(500, bottom + 28, 1, YELLOW, t);
        }
        if (!nfail) centred(bottom + 34, 2, WHITE, "UNPLUG THE CONTROLLER");
        return;
    }
    st = &steps[step];
    snprintf(t, sizeof t, "STEP %d/%d", step + 1, NSTEPS);
    centred(bottom - 6, 1, WHITE, t);
    centred(bottom + 8, 3, done_wait ? YELLOW : WHITE, st->name);
    if (done_wait) {
        int bad = nfail && failed[nfail - 1] == step;
        centred(bottom + 36, 2, YELLOW, bad ? "SKIPPED" : "OK");
    } else if (st->type == T_MOTOR) {
        centred(bottom + 36, 2, WHITE, "FEEL IT: CIRCLE   NOTHING: CROSS");
    } else if (st->type == T_STICK) {
        snprintf(t, sizeof t, "X %d   Y %d", v.stick[st->a * 2],
                 v.stick[st->a * 2 + 1]);
        centred(bottom + 36, 2, WHITE, t);
    }
    centred(bottom + 60, 1, WHITE,
            "WRONG BUTTON: FREE MODE   HOLD SELECT OR START: SKIP");
}

static void init_video(void)
{
    gs = gsKit_init_global();
    gs->PSM = GS_PSM_CT24;
    gs->PSMZ = GS_PSMZ_16S;
    gs->ZBuffering = GS_SETTING_ON;
    gs->DoubleBuffering = GS_SETTING_ON;
    gs->PrimAlphaEnable = GS_SETTING_ON;
    gs->PrimAAEnable = GS_SETTING_ON;      /* smooth edges */
    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);
    gsKit_init_screen(gs);
    gsKit_mode_switch(gs, GS_ONESHOT);
    gsKit_set_primalpha(gs, GS_SETREG_ALPHA(0, 1, 0, 1, 0), 0);
    gsKit_set_test(gs, GS_ZTEST_ON);
}

int main(void)
{
    int i, tick = 0;

    SifInitRpc(0);
    init_video();
    build_model();
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);
    padInit(0);
    for (i = 0; i < 2; i++) padPortOpen(i, 0, padBuf[i]);

    for (;;) {
        frame(tick++);
        gsKit_queue_exec(gs);
        gsKit_sync_flip(gs);
    }
    return 0;
}
