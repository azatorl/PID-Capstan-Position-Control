// Minimal software rasterizer for the capstan assembly.
// Usage: render mesh.bin W H frames.txt [extra.bin] > raw_rgb24
// extra.bin (optional): for every frame, an int count and that many triangles
// (same record layout as mesh.bin) drawn as they are, e.g. the cable.
// frames.txt lines: drum_deg shaft_deg eye_x eye_y eye_z target_x target_y target_z
// Drum and shaft axes are parallel to X; the drum turns about (y, z) = (-141.2, 68.0),
// the drive shaft about (-141.2, -67.9). Colours and groups come from mesh.bin.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { float v[9]; uint8_t g, r, gg, b; } Tri;

static const float DRUM_Y = -141.2f, DRUM_Z = 68.0f;
static const float SHAFT_Y = -141.2f, SHAFT_Z = -67.9f;
static float TGT[3];

static void rotx(float *p, float cy, float cz, float deg) {
    float a = deg * (float)M_PI / 180.f, c = cosf(a), s = sinf(a);
    float y = p[1] - cy, z = p[2] - cz;
    p[1] = cy + c * y - s * z;
    p[2] = cz + s * y + c * z;
}
static void sub(const float *a, const float *b, float *o) { for (int i = 0; i < 3; i++) o[i] = a[i] - b[i]; }
static void cross(const float *a, const float *b, float *o) {
    o[0] = a[1] * b[2] - a[2] * b[1]; o[1] = a[2] * b[0] - a[0] * b[2]; o[2] = a[0] * b[1] - a[1] * b[0];
}
static float dot(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static void norm(float *a) { float l = sqrtf(dot(a, a)); if (l > 0) for (int i = 0; i < 3; i++) a[i] /= l; }

int main(int argc, char **argv) {
    if (argc < 5) { fprintf(stderr, "usage\n"); return 1; }
    FILE *f = fopen(argv[1], "rb");
    int n; if (fread(&n, 4, 1, f) != 1) return 1;
    Tri *T = malloc(sizeof(Tri) * n);
    for (int i = 0; i < n; i++) { if (fread(T[i].v, 4, 9, f) != 9 || fread(&T[i].g, 1, 4, f) != 4) return 1; }
    fclose(f);
    int W = atoi(argv[2]), H = atoi(argv[3]), SS = 2, RW = W * SS, RH = H * SS;
    float *zb = malloc(sizeof(float) * RW * RH);
    float *cb = malloc(sizeof(float) * RW * RH * 3);
    uint8_t *out = malloc(W * H * 3);
    FILE *fr = fopen(argv[4], "r");
    FILE *fx = argc > 5 ? fopen(argv[5], "rb") : NULL;
    Tri *X = NULL; int xcap = 0;
    float drum, shaft, eye[3];
    float L1[3] = {-0.5f, -0.8f, 0.35f}, L2[3] = {0.6f, -0.2f, -0.7f};
    norm(L1); norm(L2);
    while (fscanf(fr, "%f %f %f %f %f %f %f %f", &drum, &shaft, &eye[0], &eye[1], &eye[2],
                  &TGT[0], &TGT[1], &TGT[2]) == 8) {
        float up[3] = {0, -1, 0}, fw[3], rt[3], u2[3];
        sub(TGT, eye, fw); norm(fw); cross(fw, up, rt); norm(rt); cross(rt, fw, u2);
        float fl = 1.0f / tanf(22.f * (float)M_PI / 180.f) * RH / 2;
        for (int y = 0; y < RH; y++) {
            float t = (float)y / RH;
            for (int x = 0; x < RW; x++) {
                int k = y * RW + x; zb[k] = 1e30f;
                cb[k * 3] = 0.965f; cb[k * 3 + 1] = 0.969f; cb[k * 3 + 2] = 0.976f; (void)t;
            }
        }
        int nx = 0;
        if (fx) {
            if (fread(&nx, 4, 1, fx) != 1) nx = 0;
            if (nx > xcap) { xcap = nx; X = realloc(X, sizeof(Tri) * xcap); }
            for (int i = 0; i < nx; i++)
                if (fread(X[i].v, 4, 9, fx) != 9 || fread(&X[i].g, 1, 4, fx) != 4) return 1;
        }
        for (int ii = 0; ii < n + nx; ii++) {
            Tri *tr = ii < n ? &T[ii] : &X[ii - n];
            float p[3][3];
            for (int j = 0; j < 3; j++) {
                memcpy(p[j], &tr->v[j * 3], 12);
                if (tr->g == 1) rotx(p[j], DRUM_Y, DRUM_Z, drum);
                else if (tr->g == 2) rotx(p[j], SHAFT_Y, SHAFT_Z, shaft);
            }
            float e1[3], e2[3], nn[3]; sub(p[1], p[0], e1); sub(p[2], p[0], e2); cross(e1, e2, nn); norm(nn);
            float vd[3]; sub(eye, p[0], vd); norm(vd);
            if (dot(nn, vd) < 0) for (int j = 0; j < 3; j++) nn[j] = -nn[j];
            float d1 = fmaxf(0, dot(nn, L1)), d2 = fmaxf(0, dot(nn, L2));
            float h[3]; for (int j = 0; j < 3; j++) h[j] = L1[j] + vd[j]; norm(h);
            float sp = powf(fmaxf(0, dot(nn, h)), 40.f) * 0.25f;
            float sh = 0.30f + 0.62f * d1 + 0.22f * d2;
            float base[3] = {tr->r / 255.f, tr->gg / 255.f, tr->b / 255.f};
            float c[3]; for (int j = 0; j < 3; j++) c[j] = fminf(1.f, base[j] * sh + sp);
            float sx[3], sy[3], sz[3]; int ok = 1;
            for (int j = 0; j < 3; j++) {
                float d[3]; sub(p[j], eye, d);
                float zc = dot(d, fw); if (zc < 1) { ok = 0; break; }
                sx[j] = RW / 2 + dot(d, rt) * fl / zc; sy[j] = RH / 2 - dot(d, u2) * fl / zc; sz[j] = zc;
            }
            if (!ok) continue;
            float area = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]);
            if (fabsf(area) < 1e-6f) continue;
            int x0 = (int)fmaxf(0, floorf(fminf(sx[0], fminf(sx[1], sx[2]))));
            int x1 = (int)fminf(RW - 1, ceilf(fmaxf(sx[0], fmaxf(sx[1], sx[2]))));
            int y0 = (int)fmaxf(0, floorf(fminf(sy[0], fminf(sy[1], sy[2]))));
            int y1 = (int)fminf(RH - 1, ceilf(fmaxf(sy[0], fmaxf(sy[1], sy[2]))));
            for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
                float px = x + 0.5f, py = y + 0.5f;
                float w0 = ((sx[1] - px) * (sy[2] - py) - (sx[2] - px) * (sy[1] - py)) / area;
                float w1 = ((sx[2] - px) * (sy[0] - py) - (sx[0] - px) * (sy[2] - py)) / area;
                float w2 = 1 - w0 - w1;
                if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                float z = w0 * sz[0] + w1 * sz[1] + w2 * sz[2];
                int k = y * RW + x;
                if (z < zb[k]) { zb[k] = z; cb[k * 3] = c[0]; cb[k * 3 + 1] = c[1]; cb[k * 3 + 2] = c[2]; }
            }
        }
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) for (int ch = 0; ch < 3; ch++) {
            float s = 0;
            for (int a = 0; a < SS; a++) for (int b = 0; b < SS; b++) s += cb[((y * SS + a) * RW + x * SS + b) * 3 + ch];
            float v = s / (SS * SS);

            out[(y * W + x) * 3 + ch] = (uint8_t)fminf(255.f, fmaxf(0.f, v * 255.f + 0.5f));
        }
        fwrite(out, 1, W * H * 3, stdout);
    }
    return 0;
}
