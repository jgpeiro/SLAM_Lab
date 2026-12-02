/*
 * sim.c - the simulated world: truth raster, differential-drive robot with collision stop, odometry with
 * the noise model of Probabilistic Robotics, LiDAR (SIMSCAN job) and the pillar detector.
 * SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"
#include "worlds.h"

static const float ALPHA[4] = {0.05f, 0.03f, 0.05f, 0.01f};   /* rot/rot, rot/m, m/m, m/rad */
static const float NOISE_K[3] = {0.5f, 1.0f, 2.0f};

int world_pillars(int w, const int16_t **p)
{
    *p = W_PIL[WORLD[w].p0];
    return WORLD[w].np;
}

int occ_truth(int cx, int cy)
{
    if (cx < 0 || cy < 0 || cx >= GW || cy >= GH) return 1;
    return (int)CELL_T(GRID[cy * GW + cx]);
}

void sim_load_world(int w)
{
    const world_t *wd = &WORLD[w];
    uint8_t row[GW];
    for (int j = 0; j < GH; j++) {
        int yc = (2 * j + 1) * 125;                         /* cell centre in 1/4 mm */
        for (int i = 0; i < GW; i++) row[i] = 0;
        for (int r = wd->r0; r < wd->r0 + wd->nr; r++) {
            const int16_t *q = W_RECT[r];
            if (yc < 4 * q[1] || yc > 4 * q[3]) continue;
            for (int i = 0; i < GW; i++) {
                int xc = (2 * i + 1) * 125;
                if (xc >= 4 * q[0] && xc <= 4 * q[2]) row[i] = 1;
            }
        }
        for (int p = wd->p0; p < wd->p0 + wd->np; p++) {
            const int16_t *q = W_PIL[p];
            int dy = yc - 4 * q[1];
            if (dy > 4 * q[2] || -dy > 4 * q[2]) continue;
            for (int i = 0; i < GW; i++) {
                int dx = (2 * i + 1) * 125 - 4 * q[0];
                if (dx > 4 * q[2] || -dx > 4 * q[2]) continue;
                if (dx * dx + dy * dy <= 16 * q[2] * q[2]) row[i] = 1;
            }
        }
        for (int i = 0; i < GW; i++) GRID[j * GW + i] = ((uint32_t)row[i] << 8) | (7u << 5);
    }
    R.nreach = W_REACH[w];
}

pose_t pose_add(pose_t p, float r1, float t, float r2)
{
    pose_t q;
    float a = p.t + r1;
    q.x = p.x + t * fcos(a);
    q.y = p.y + t * fsin(a);
    q.t = fwrap(a + r2);
    return q;
}

void sim_reset(void)
{
    const world_t *wd = &WORLD[R.c.world];
    pose_t s = {(float)wd->sx * 0.001f, (float)wd->sy * 0.001f, (float)wd->st * 0.001f};
    R.tru = R.est = R.odo = s;
}

/* does the robot (radius 0.12 m + 2 cm margin) at (x, y) touch a truth cell? */
static int collides(float x, float y)
{
    int cx = (int)(x * CELLS_F), cy = (int)(y * CELLS_F);
    for (int j = cy - 3; j <= cy + 3; j++)
        for (int i = cx - 3; i <= cx + 3; i++) {
            /* distance from (x, y) to the nearest point of cell (i, j) */
            float qx = x * CELLS_F, qy = y * CELLS_F;
            float ex = qx < (float)i ? (float)i - qx : qx > (float)(i + 1) ? qx - (float)(i + 1) : 0.0f;
            float ey = qy < (float)j ? (float)j - qy : qy > (float)(j + 1) ? qy - (float)(j + 1) : 0.0f;
            if (ex * ex + ey * ey < 0.14f * 0.14f * CELLS_F * CELLS_F && occ_truth(i, j)) return 1;
        }
    return 0;
}

void sim_move(float v, float w)
{
    pose_t a = R.tru, b;
    float tm = a.t + 0.5f * w * DT;
    b.x = a.x + v * DT * fcos(tm);
    b.y = a.y + v * DT * fsin(tm);
    b.t = fwrap(a.t + w * DT);
    if (v != 0.0f && collides(b.x, b.y)) { b.x = a.x; b.y = a.y; R.collisions++; }
    float dx = b.x - a.x, dy = b.y - a.y;
    float dt = fsqrt(dx * dx + dy * dy);
    float r1 = dt > 1e-4f ? fwrap(fatan2(dy, dx) - a.t) : 0.0f;
    if (fabsf_(r1) > 0.5f * PI_F) { r1 = fwrap(r1 + PI_F); dt = -dt; }     /* backwards */
    float r2 = fwrap(b.t - a.t - r1);
    float k = NOISE_K[R.c.noise];
    float s1 = k * (ALPHA[0] * fabsf_(r1) + ALPHA[1] * fabsf_(dt));
    float s2 = k * (ALPHA[2] * fabsf_(dt) + ALPHA[3] * (fabsf_(r1) + fabsf_(r2)));
    float s3 = k * (ALPHA[0] * fabsf_(r2) + ALPHA[1] * fabsf_(dt));
    R.ux = r1 + s1 * rnd_n(&R.rng_sim);
    R.uy = dt + s2 * rnd_n(&R.rng_sim);
    R.ut = r2 + s3 * rnd_n(&R.rng_sim);
    R.tru = b;
    R.odo = pose_add(R.odo, R.ux, R.uy, R.ut);
    R.path += fabsf_(dt);
}

void sim_sense(void)
{
    eng_pose(R.tru.x, R.tru.y, R.tru.t);
    eng_beams(128, 0, 8);
    SL_WR(SL_SEED, R.seed_scan);
    eng_run(OP_SIMSCAN);
    R.seed_scan = SL_RD(SL_SEED);
    /* pillar detector: centres within 3.5 m whose nearest beam reaches the pillar surface */
    const int16_t *p;
    int np = world_pillars(R.c.world, &p);
    R.ndet = 0;
    for (int i = 0; i < np; i++, p += 3) {
        float dx = (float)p[0] * 0.001f - R.tru.x, dy = (float)p[1] * 0.001f - R.tru.y;
        float d = fsqrt(dx * dx + dy * dy);
        if (d > 3.5f) continue;
        float br = fwrap(fatan2(dy, dx) - R.tru.t);
        int b = iround(br * (64.0f / PI_F)) & 127;
        uint32_t s = scan_rd(b);
        if ((s >> 16) & 1) {
            float rs = (float)(s & 0x7FFF) * (1.0f / (256.0f * CELLS_F));
            if (rs < d - (float)p[2] * 0.001f - 0.05f) continue;    /* blocked */
        }
        if (R.ndet >= 12) break;
        det_t *e = &R.det[R.ndet++];
        e->r = d + 0.03f * rnd_n(&R.rng_sim);
        e->b = fwrap(br + 0.0174533f * rnd_n(&R.rng_sim));
        e->id = (uint8_t)i;
    }
}
