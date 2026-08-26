/*
 * GdPathfind — cell-by-cell geo A* for Glory Days L2Server.
 *
 * Hooks CPathNodeWorld::FindPath (RVA 0x462E08). Fat-straight MoveStraight3
 * still wins (return 0). Otherwise 8-connected geo-cell A* using
 * MoveStraight3 for NSWE, string-pull the first corner, return 1.
 * Fail falls back to the original pathnode A*.
 *
 * extenders/GdPathfind.ini [GdPathfind]
 *   Host=L2Server.exe
 *   HostSha256=<sha256 of that exe>
 *   GeoPathFind=true          (click / CMoveAction)
 *   GeoPathFindAction=true    (NPC/attack / CMoveToTargetAction)
 *   PathFindBudget=15000
 *   WallClearance=24
 *
 * Lookahead: CMoveAction::SetMoving (RVA 0x3C2303) used to repath only at
 * dist^2 <= 1.0. That arrives, stops, then FindPath. The compare is replaced
 * with dist^2 vs (speed * LEAD_SEC)^2 (~150ms of travel). CalcMidDest is
 * hooked so the next move tick is scheduled LEAD_MS before the waypoint
 * instead of on arrival — otherwise the 800ms grid still hits the corner.
 *
 * Talk/attack: CMoveToTargetAction::SetMoving skipped FindPath for users
 * (vt+0x168) and sent MoveToPawn — the client interpolates a straight line
 * at the NPC. With GeoPathFindAction, users take the NPC FindPath branch
 * (MoveToLocation hops). In-range users still MoveToPawn when geo is clear.
 * CalcMidDest writes action+0x6d when the hop fits in one 800ms slice.
 * CMoveAction ignores that on a waypoint; CMoveToTargetAction::OnTick used
 * it to OnEnd — first hop then stop. OnTick now SetMoving again instead.
 *
 * Skill/attack LOS is CWorldPlaneCollision::CheckCollision (mesh), not geo.
 * Geo can chord through a building the mesh still blocks — NeedMove must
 * not stop, and FindPath must not return 0, until the mesh ray is clear.
 */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <bcrypt.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#if defined(_MSC_VER)
#include <intrin.h>
#define FASTCALL __fastcall
#define PF_RETURN_ADDR() ((uintptr_t)_ReturnAddress())
#pragma comment(lib, "kernel32.lib")
#pragma comment(lib, "bcrypt.lib")
#else
#define FASTCALL
#define PF_RETURN_ADDR() ((uintptr_t)__builtin_return_address(0))
#endif

#define RVA_FINDPATH       0x462E08u
#define RVA_MOVESTRAIGHT3  0x2DEF20u
#define RVA_GETMGR         0x6B6FF4u
#define STOLEN             16
#define MAX_STRAIGHT       8192.0
#define UP_STEP            16
#define DOWN_STEP          96
#define MAX_NODES          16384
#define HEAP_CAP           65536
#define PATH_CAP           4096
#define HASH_CAP           32768
#define CLEARANCE          24
#define FAT                18.0
#define WALL_COST          48.f
#define HUG_COST           36.f
#define REVERSE_COST       400.f
#define SIDE_DEAD          256.0
#define DEST_MATCH         (48.0 * 48.0)
#define MIN_HOP            8.0
#define WALL_CAP           256
#define RVA_MOVE_LOOKAHEAD 0x3C2303u /* COMISD dist^2, 1.0 in CMoveAction::SetMoving */
#define RVA_CALCMIDDEST    0x3BEBBCu
#define STOLEN_MID         19
/* CMoveToTargetAction::SetMoving — IsUser JZ to FindPath (VA 0x7c39af) */
#define RVA_TARGET_USER_JZ     0x3C39AFu
/* same function — in-range IsUser JNZ MoveToPawn (VA 0x7c32f3) */
#define RVA_TARGET_INRANGE_JNZ 0x3C32F3u
/* CMoveToTargetAction::OnStart in-range IsUser JNZ MoveToPawn (VA 0x7c5477) */
#define RVA_ONSTART_INRANGE_JNZ 0x3C5477u
/* CMoveToTargetAction::OnTick — CMP [action+0x6d],0 then OnEnd (VA 0x7c5874) */
#define RVA_TARGET_ONTICK_LAST 0x3C5874u
#define RVA_NEEDMOVE           0x3C19C0u
#define STOLEN_NEED            18
#define RVA_CHECKCOLLISION     0x6CBC54u
#define VA_WORLDPLANE          0x2E1F10C0ull
/* FindPath callers (RVA). Click vs NPC/attack is which SetMoving called us. */
#define RVA_MOVEACTION_LO      0x3C2100u
#define RVA_MOVEACTION_HI      0x3C2918u
#define RVA_TARGETACTION_LO    0x3C3184u
#define RVA_TARGETACTION_HI    0x3C4108u
#define RVA_TARGET_VEHICLE_LO  0x19B07Cu
#define RVA_TARGET_VEHICLE_HI  0x19B5EDu
#define OFF_CREATURE_SHARE 0xB08
#define OFF_SPEED          0x2C28
#define OFF_WAYPOINT_FLAG  0x89
#define OFF_DURATION       0x68
#define MOVE_TICK_SEC      0.8
#define LEAD_SEC           0.15
#define LEAD_MS            150
#define MIN_TICK_MS        100
#define ARRIVED            16.0
#define CORNER_SKIP        32.0
#define LOS_CLOSE          8.0
#define STICK_CAP          64
#define STICK_PATH         128
#define STICK_PASS         32.0
#define SIDE_HOP           48.0

typedef struct {
    double x, y, z;
} FVector;

typedef unsigned char (FASTCALL *MoveStraight3_fn)(
    void *geo, const FVector *start, const FVector *dest, double maxdist,
    FVector *out_pos, unsigned char *out_flag, double *out_travelled);

typedef void *(FASTCALL *GetMgr_fn)(void);
typedef void *(FASTCALL *VGetGeo_fn)(void *mgr);

typedef int (FASTCALL *FindPath_fn)(
    void *world, const FVector *start, const FVector *dest, FVector *out,
    unsigned budget, void *creature);

typedef void (FASTCALL *CalcMidDest_fn)(
    void *action, const FVector *from, FVector *to, double speed,
    FVector *out_mid, int *out_dur, unsigned char *flag7,
    unsigned char *flag8, unsigned char unk, void *creature);

typedef unsigned char (FASTCALL *NeedMove_fn)(void *creature, void *target,
                                              double range);

typedef FVector *(FASTCALL *GetPos_fn)(void *obj, FVector *out);

typedef unsigned char (FASTCALL *CheckCollision_fn)(
    void *plane, const FVector *from, const FVector *to, double radius,
    FVector *out_hit, int id, unsigned char flag);

typedef struct {
    int gx, gy, z;
    int parent;
    short ox, oy;
    float g, f;
} Node;

typedef struct {
    Node nodes[MAX_NODES];
    int heap[HEAP_CAP];
    int hkey[HASH_CAP];
    int hval[HASH_CAP];
    FVector path[PATH_CAP];
    int n, heap_n, path_n;
    unsigned char closed[MAX_NODES];
} Scratch;

static FindPath_fn g_orig;
static unsigned char g_tramp[STOLEN + 16];
static CalcMidDest_fn g_orig_calcmid;
static unsigned char g_tramp_mid[STOLEN_MID + 16];
static NeedMove_fn g_orig_need;
static unsigned char g_tramp_need[STOLEN_NEED + 16];
static MoveStraight3_fn g_ms;
static GetMgr_fn g_getmgr;
static CheckCollision_fn g_checkcol;
static DWORD g_tls_idx = TLS_OUT_OF_INDEXES;
static volatile LONG g_ready;
static HINSTANCE g_self;
static uintptr_t g_image;
static int g_click = 1;
static int g_action = 1;
static int g_budget = 8000;
static int g_clearance = CLEARANCE;
static double g_fat = FAT;
static int g_log;
static wchar_t g_host[64];
static unsigned char g_want_sha[32];
static int g_have_sha;

typedef struct {
    void *creature;
    FVector dest;
    FVector hop;
    FVector origin;
    FVector path[STICK_PATH];
    int path_n;
    int idx;
    double best;
    double hx, hy;
    int side;
    int valid;
} Stick;

static Stick g_stick[STICK_CAP];
static CRITICAL_SECTION g_stick_cs;
static volatile LONG g_stick_init;

static size_t wlen(const wchar_t *s)
{
    size_t n = 0;
    while (s[n])
        n++;
    return n;
}

static int wicmp(const wchar_t *a, const wchar_t *b)
{
    for (;;) {
        wchar_t ca = *a++, cb = *b++;
        if (ca >= L'A' && ca <= L'Z')
            ca = (wchar_t)(ca - L'A' + L'a');
        if (cb >= L'A' && cb <= L'Z')
            cb = (wchar_t)(cb - L'A' + L'a');
        if (ca != cb)
            return (int)ca - (int)cb;
        if (!ca)
            return 0;
    }
}

static int ini_true(const wchar_t *s)
{
    return wicmp(s, L"true") == 0 || wicmp(s, L"1") == 0 || wicmp(s, L"yes") == 0;
}

static unsigned hash_pack(int gx, int gy, int z)
{
    unsigned k = (unsigned)gx * 73856093u ^ (unsigned)gy * 19349663u ^
                 (unsigned)(z >> 3) * 83492791u;
    return k & (HASH_CAP - 1);
}

static int hash_get(Scratch *s, int gx, int gy, int z)
{
    unsigned i = hash_pack(gx, gy, z);
    int n;
    for (n = 0; n < 32; n++, i = (i + 1) & (HASH_CAP - 1)) {
        if (s->hkey[i] == 0)
            return -1;
        if (s->hval[i] >= 0) {
            Node *nd = &s->nodes[s->hval[i]];
            int dz = nd->z > z ? nd->z - z : z - nd->z;
            if (nd->gx == gx && nd->gy == gy && dz <= 8)
                return s->hval[i];
        }
    }
    return -1;
}

static void hash_put(Scratch *s, int gx, int gy, int z, int idx)
{
    unsigned i = hash_pack(gx, gy, z);
    int n;
    for (n = 0; n < 32; n++, i = (i + 1) & (HASH_CAP - 1)) {
        if (s->hkey[i] == 0 || s->hval[i] == idx) {
            s->hkey[i] = 1;
            s->hval[i] = idx;
            return;
        }
    }
}

static int gx_of(int x) { return (x + 0x50000) >> 4; }
static int gy_of(int y) { return (y + 0x40000) >> 4; }
static int cx_of(int gx) { return (gx << 4) - 0x50000 + 8; }
static int cy_of(int gy) { return (gy << 4) - 0x40000 + 8; }

static float octile(int dx, int dy)
{
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    return (dx > dy) ? (float)(dx * 16 + dy * 6) : (float)(dy * 16 + dx * 6);
}

static void *geo_ptr(void)
{
    void *mgr;
    void **vt;
    if (!g_getmgr)
        return NULL;
    mgr = g_getmgr();
    if (!mgr)
        return NULL;
    vt = *(void ***)mgr;
    if (!vt)
        return NULL;
    return ((VGetGeo_fn)vt[4])(mgr);
}

static double creature_radius(void *obj)
{
    void **vt;
    if (!obj)
        return 0.0;
    vt = *(void ***)obj;
    if (!vt || !vt[0xA0 / 8])
        return 0.0;
    return ((double (FASTCALL *)(void *))vt[0xA0 / 8])(obj);
}

static int creature_id(void *obj)
{
    void **vt;
    if (!obj)
        return 0;
    vt = *(void ***)obj;
    if (!vt || !vt[0xB8 / 8])
        return 0;
    return ((int (FASTCALL *)(void *))vt[0xB8 / 8])(obj);
}

static int world_blocks(void *creature, const FVector *a, const FVector *b,
                        double dest_r);

static int move3(void *geo, const FVector *a, const FVector *b, double cap,
                 FVector *last)
{
    unsigned char flag = 0;
    double travelled = 0.0;
    FVector tmp;
    if (!g_ms)
        return 0;
    tmp.x = tmp.y = tmp.z = 0.0;
    if (!g_ms(geo, a, b, cap, &tmp, &flag, &travelled))
        return 0;
    if (last)
        *last = tmp;
    return 1;
}

static int los(void *geo, const FVector *a, const FVector *b, FVector *last)
{
    return move3(geo, a, b, MAX_STRAIGHT, last);
}

/* Center ray plus a pawn-width corridor. Geo LOS along the cell
 * center can still scrape a client mesh (lamp post, wall corner). */
static int fat_los(void *geo, const FVector *a, const FVector *b)
{
    FVector la, lb;
    double dx, dy, inv, px, py;
    if (!los(geo, a, b, NULL))
        return 0;
    dx = b->x - a->x;
    dy = b->y - a->y;
    inv = dx * dx + dy * dy;
    if (inv < 16.0 || g_fat < 1.0)
        return 1;
    inv = g_fat / sqrt(inv);
    px = -dy * inv;
    py = dx * inv;
    la = *a;
    lb = *b;
    la.x += px;
    la.y += py;
    lb.x += px;
    lb.y += py;
    if (!los(geo, &la, &lb, NULL))
        return 0;
    la.x = a->x - px;
    la.y = a->y - py;
    lb.x = b->x - px;
    lb.y = b->y - py;
    return los(geo, &la, &lb, NULL);
}

static int chebyshev(int ax, int ay, int bx, int by)
{
    int dx = ax - bx, dy = ay - by;
    if (dx < 0)
        dx = -dx;
    if (dy < 0)
        dy = -dy;
    return dx > dy ? dx : dy;
}

static int hugging(const int *wx, const int *wy, int nw, int gx, int gy)
{
    int i;
    for (i = 0; i < nw; i++) {
        if (chebyshev(gx, gy, wx[i], wy[i]) <= 1)
            return 1;
    }
    return 0;
}

static int step_ok(void *geo, const FVector *from, int ngx, int ngy, FVector *to)
{
    FVector dest, last;
    int dz;
    dest.x = (double)cx_of(ngx);
    dest.y = (double)cy_of(ngy);
    dest.z = from->z;
    last = dest;
    if (!move3(geo, from, &dest, 48.0, &last))
        return 0;
    if (gx_of((int)last.x) != ngx || gy_of((int)last.y) != ngy)
        return 0;
    dz = (int)last.z - (int)from->z;
    if (dz > UP_STEP || dz < -DOWN_STEP)
        return 0;
    *to = last;
    return 1;
}

static void heap_push(Scratch *s, int i)
{
    int n;
    if (s->heap_n >= HEAP_CAP)
        return;
    n = s->heap_n++;
    s->heap[n] = i;
    while (n > 0) {
        int p = (n - 1) >> 1;
        int t;
        if (s->nodes[s->heap[p]].f <= s->nodes[s->heap[n]].f)
            break;
        t = s->heap[p];
        s->heap[p] = s->heap[n];
        s->heap[n] = t;
        n = p;
    }
}

static int heap_pop(Scratch *s)
{
    int r = s->heap[0];
    int n = --s->heap_n;
    int i = 0;
    if (n <= 0)
        return r;
    s->heap[0] = s->heap[n];
    for (;;) {
        int l = i * 2 + 1, rc = l + 1, best = i, t;
        if (l < n && s->nodes[s->heap[l]].f < s->nodes[s->heap[best]].f)
            best = l;
        if (rc < n && s->nodes[s->heap[rc]].f < s->nodes[s->heap[best]].f)
            best = rc;
        if (best == i)
            break;
        t = s->heap[i];
        s->heap[i] = s->heap[best];
        s->heap[best] = t;
        i = best;
    }
    return r;
}

static Scratch *scratch_get(void)
{
    Scratch *s;
    if (g_tls_idx == TLS_OUT_OF_INDEXES)
        return NULL;
    s = (Scratch *)TlsGetValue(g_tls_idx);
    if (s)
        return s;
    s = (Scratch *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(Scratch));
    if (!s)
        return NULL;
    if (!TlsSetValue(g_tls_idx, s)) {
        HeapFree(GetProcessHeap(), 0, s);
        return NULL;
    }
    return s;
}

static int fill_path(Scratch *s, const FVector *start, const FVector *dest,
                    int sgx, int sgy, int goal, int append_dest)
{
    int chain[PATH_CAP];
    int cn = 0, u = goal, k, n;
    int tgx, tgy, skip_close;
    if (!s || goal < 0)
        return 0;
    while (u >= 0 && cn < PATH_CAP) {
        chain[cn++] = u;
        u = s->nodes[u].parent;
    }
    if (cn < 1)
        return 0;
    tgx = gx_of((int)dest->x);
    tgy = gy_of((int)dest->y);
    /* Short wrap-around (click just past a wall) has few cells. Skipping
     * the first of them leaves [start, dest] and walks through the wall. */
    skip_close = (cn > 6);
    s->path[0] = *start;
    n = 1;
    for (k = cn - 2; k >= 0 && n < PATH_CAP - 1; k--) {
        Node *nd = &s->nodes[chain[k]];
        int adx, ady, off;
        adx = nd->gx - sgx;
        if (adx < 0)
            adx = -adx;
        ady = nd->gy - sgy;
        if (ady < 0)
            ady = -ady;
        if (skip_close && n == 1 && adx + ady < 2 && k > 0)
            continue;
        off = g_clearance;
        if (chebyshev(nd->gx, nd->gy, tgx, tgy) <= 2)
            off = 0;
        s->path[n].x = (double)(cx_of(nd->gx) + nd->ox * off);
        s->path[n].y = (double)(cy_of(nd->gy) + nd->oy * off);
        s->path[n].z = (double)nd->z;
        n++;
    }
    if (append_dest && n < PATH_CAP)
        s->path[n++] = *dest;
    s->path_n = n;
    return n;
}

static int best_progress(Scratch *s, int sgx, int sgy, int tgx, int tgy)
{
    int i, best, adx, ady;
    float besth, h;
    if (!s || s->n < 2)
        return -1;
    best = -1;
    besth = 1.0e30f;
    for (i = 1; i < s->n; i++) {
        adx = s->nodes[i].gx - sgx;
        if (adx < 0)
            adx = -adx;
        ady = s->nodes[i].gy - sgy;
        if (ady < 0)
            ady = -ady;
        if (adx + ady < 2)
            continue;
        h = octile(s->nodes[i].gx - tgx, s->nodes[i].gy - tgy);
        if (h < besth) {
            besth = h;
            best = i;
        }
    }
    return best;
}

static int astar(void *geo, const FVector *start, const FVector *dest,
                 int budget, double hx, double hy, void *creature)
{
    Scratch *s = scratch_get();
    int sgx = gx_of((int)start->x), sgy = gy_of((int)start->y);
    int tgx = gx_of((int)dest->x), tgy = gy_of((int)dest->y);
    int i, goal = -1, nwall = 0;
    int wallx[WALL_CAP], wally[WALL_CAP];
    const int dx8[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
    const int dy8[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    const float cost8[8] = { 16.f, 22.f, 16.f, 22.f, 16.f, 22.f, 16.f, 22.f };

    if (!s)
        return 0;
    if (budget < 64)
        budget = 64;
    if (budget > MAX_NODES - 2)
        budget = MAX_NODES - 2;

    s->n = 0;
    s->heap_n = 0;
    s->path_n = 0;
    memset(s->closed, 0, sizeof(s->closed));
    memset(s->hkey, 0, sizeof(s->hkey));

    s->nodes[0].gx = sgx;
    s->nodes[0].gy = sgy;
    s->nodes[0].z = (int)start->z;
    s->nodes[0].parent = -1;
    s->nodes[0].ox = 0;
    s->nodes[0].oy = 0;
    s->nodes[0].g = 0.f;
    s->nodes[0].f = octile(sgx - tgx, sgy - tgy);
    s->n = 1;
    hash_put(s, sgx, sgy, (int)start->z, 0);
    heap_push(s, 0);

    while (s->heap_n > 0 && s->n < budget) {
        int u = heap_pop(s);
        Node *un;
        FVector from;
        if (s->closed[u])
            continue;
        s->closed[u] = 1;
        un = &s->nodes[u];
        if (u == 0) {
            from = *start;
        } else {
            from.x = (double)(cx_of(un->gx) + un->ox * g_clearance);
            from.y = (double)(cy_of(un->gy) + un->oy * g_clearance);
            from.z = (double)un->z;
        }
        if (un->gx == tgx && un->gy == tgy) {
            goal = u;
            break;
        }
        /* Thin LOS from the start-side of a post chords along its face.
         * Finish only when dest is fat-clear from here. */
        {
            int adx = un->gx - sgx, ady = un->gy - sgy;
            if (adx < 0)
                adx = -adx;
            if (ady < 0)
                ady = -ady;
            if (u != 0 && adx + ady >= 2 && los(geo, &from, dest, NULL) &&
                fat_los(geo, &from, dest) &&
                !world_blocks(creature, &from, dest, 16.0)) {
                goal = u;
                break;
            }
        }
        {
            int ok[8];
            FVector tos[8];
            int px = 0, py = 0, nfail = 0;
            for (i = 0; i < 8; i++) {
                ok[i] = step_ok(geo, &from, un->gx + dx8[i], un->gy + dy8[i],
                                &tos[i]);
                if (!ok[i]) {
                    px -= dx8[i];
                    py -= dy8[i];
                    nfail++;
                    if (nwall < WALL_CAP) {
                        wallx[nwall] = un->gx + dx8[i];
                        wally[nwall] = un->gy + dy8[i];
                        nwall++;
                    }
                }
            }
            if (px > 1) px = 1;
            if (px < -1) px = -1;
            if (py > 1) py = 1;
            if (py < -1) py = -1;
            for (i = 0; i < 8; i++) {
                int ngx, ngy, v, dz, diag;
                float ng;
                if (!ok[i])
                    continue;
                ngx = un->gx + dx8[i];
                ngy = un->gy + dy8[i];
                diag = (dx8[i] != 0 && dy8[i] != 0);
                ng = un->g + cost8[i];
                if (nfail)
                    ng += WALL_COST;
                if (diag && nfail)
                    ng += WALL_COST;
                if (hugging(wallx, wally, nwall, ngx, ngy))
                    ng += HUG_COST;
                if ((hx != 0.0 || hy != 0.0) &&
                    (hx * (double)dx8[i] + hy * (double)dy8[i]) < 0.0)
                    ng += REVERSE_COST;
                dz = (int)tos[i].z;
                v = hash_get(s, ngx, ngy, dz);
                if (v >= 0) {
                    if (ng >= s->nodes[v].g)
                        continue;
                    if (s->closed[v])
                        continue;
                } else {
                    if (s->n >= budget)
                        break;
                    v = s->n++;
                    s->closed[v] = 0;
                    hash_put(s, ngx, ngy, dz, v);
                }
                s->nodes[v].gx = ngx;
                s->nodes[v].gy = ngy;
                s->nodes[v].z = dz;
                s->nodes[v].parent = u;
                s->nodes[v].ox = (short)px;
                s->nodes[v].oy = (short)py;
                s->nodes[v].g = ng;
                s->nodes[v].f = ng + octile(ngx - tgx, ngy - tgy);
                heap_push(s, v);
            }
        }
    }

    if (goal < 0)
        goal = best_progress(s, sgx, sgy, tgx, tgy);
    if (goal < 0)
        return 0;
    return fill_path(s, start, dest, sgx, sgy, goal, 1);
}

static double dist2xy(const FVector *a, const FVector *b)
{
    double dx = a->x - b->x, dy = a->y - b->y;
    return dx * dx + dy * dy;
}

/* Mesh ray used by SetMoving / skills. Hit within dest_r of dest is the
 * target body (or the hop point), not a wall. */
static int world_blocks(void *creature, const FVector *a, const FVector *b,
                        double dest_r)
{
    FVector hit;
    double r, slack;
    int id;

    if (!g_checkcol || !creature || !a || !b)
        return 0;
    r = creature_radius(creature);
    id = creature_id(creature);
    hit.x = hit.y = hit.z = 0.0;
    if (!g_checkcol((void *)(uintptr_t)VA_WORLDPLANE, a, b, r, &hit, id, 0))
        return 0;
    slack = dest_r;
    if (slack < 16.0)
        slack = 16.0;
    if (dist2xy(&hit, b) <= slack * slack)
        return 0;
    return 1;
}

static int see_clear(void *geo, void *creature, const FVector *a,
                     const FVector *b, double dest_r)
{
    if (!fat_los(geo, a, b))
        return 0;
    return !world_blocks(creature, a, b, dest_r);
}

/* Furthest hop from start that a pawn-width corridor can take.
 * Never dest — that chord is the clip. Need at least one intermediate.
 * Stop at the first fat miss: a fat-clear stretch is one hop, not chopped
 * segments, and a later vertex after a fail would cut the corner. */
static int first_corner(void *geo, FVector *path, int n, FVector *out,
                        void *creature)
{
    int i, best;
    double d2;
    if (n < 2)
            return 0;
    /* [start, dest] with no wrap vertex: the caller already rejected
     * fat-LOS to dest. Returning dest here walks into the wall. */
    if (n == 2)
        return 0;
    best = 1;
    while (best < n - 1) {
        d2 = dist2xy(&path[0], &path[best]);
        if (d2 >= ARRIVED * ARRIVED &&
            see_clear(geo, creature, &path[0], &path[best], 16.0))
            break;
        best++;
    }
    if (best >= n - 1)
        return 0;
    for (i = best + 1; i < n - 1; i++) {
        if (!see_clear(geo, creature, &path[0], &path[i], 16.0))
            break;
        best = i;
    }
    *out = path[best];
    return 1;
}

/* ~150ms of this pawn's speed — same window as the SetMoving / CalcMidDest patches. */
static double lead_dist(void *creature)
{
    void *share;
    double sp;
    if (!creature)
        return 40.0;
    share = *(void **)((char *)creature + OFF_CREATURE_SHARE);
    if (!share)
        return 40.0;
    sp = *(double *)((char *)share + OFF_SPEED);
    if (!(sp > 40.0) || sp > 2000.0)
        return 40.0;
    return sp * LEAD_SEC + ARRIVED;
}

/* Same dest, still on last geo path: next hop without re-running A*. */
static int continue_path(void *geo, Scratch *s, const FVector *start,
                         const FVector *dest, void *creature, FVector *out)
{
    FVector tmp[PATH_CAP];
    int i, k, n, best;
    double best2, d2;
    if (!s || s->path_n < 3)
        return 0;
    if (dist2xy(&s->path[s->path_n - 1], dest) > DEST_MATCH)
        return 0;
    best = -1;
    best2 = 48.0 * 48.0;
    for (i = 0; i < s->path_n - 1; i++) {
        d2 = dist2xy(start, &s->path[i]);
        if (d2 < best2) {
            best2 = d2;
            best = i;
        }
    }
    if (best < 0)
        return 0;
    while (best < s->path_n - 1 &&
           dist2xy(start, &s->path[best]) < ARRIVED * ARRIVED)
        best++;
    if (best >= s->path_n - 1)
        return 0;
    tmp[0] = *start;
    n = 1;
    for (k = best; k < s->path_n && n < PATH_CAP; k++)
        tmp[n++] = s->path[k];
    return first_corner(geo, tmp, n, out, creature);
}

static int hex_nibble(wchar_t c)
{
    if (c >= L'0' && c <= L'9')
        return (int)(c - L'0');
    if (c >= L'a' && c <= L'f')
        return (int)(c - L'a' + 10);
    if (c >= L'A' && c <= L'F')
        return (int)(c - L'A' + 10);
    return -1;
}

static int parse_sha256(const wchar_t *s, unsigned char out[32])
{
    int n = 0, hi = -1, v;
    if (!s)
        return 0;
    for (; *s; s++) {
        if (*s == L' ' || *s == L'\t' || *s == L'-')
            continue;
        v = hex_nibble(*s);
        if (v < 0)
            return 0;
        if (hi < 0) {
            hi = v;
        } else {
            if (n >= 32)
                return 0;
            out[n++] = (unsigned char)((hi << 4) | v);
            hi = -1;
        }
    }
    return n == 32 && hi < 0;
}

static int sha256_file(const wchar_t *path, unsigned char out[32])
{
    BCRYPT_ALG_HANDLE alg = NULL;
    BCRYPT_HASH_HANDLE hash = NULL;
    HANDLE f;
    unsigned char buf[65536];
    DWORD n, hlen = 32;
    int ok = 0;

    f = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                    NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (f == INVALID_HANDLE_VALUE)
        return 0;
    if (BCryptOpenAlgorithmProvider(&alg, BCRYPT_SHA256_ALGORITHM, NULL, 0) != 0)
        goto done;
    if (BCryptCreateHash(alg, &hash, NULL, 0, NULL, 0, 0) != 0)
        goto done;
    for (;;) {
        if (!ReadFile(f, buf, sizeof buf, &n, NULL))
            goto done;
        if (n == 0)
            break;
        if (BCryptHashData(hash, buf, n, 0) != 0)
            goto done;
    }
    if (BCryptFinishHash(hash, out, hlen, 0) != 0)
        goto done;
    ok = 1;
done:
    if (hash)
        BCryptDestroyHash(hash);
    if (alg)
        BCryptCloseAlgorithmProvider(alg, 0);
    CloseHandle(f);
    return ok;
}

static const wchar_t *exe_basename(const wchar_t *path)
{
    const wchar_t *base = path, *p;
    for (p = path; *p; p++) {
        if (*p == L'\\' || *p == L'/')
            base = p + 1;
    }
    return base;
}

static int ini_path(wchar_t *ini, size_t cap)
{
    DWORD n;
    size_t i;
    wchar_t *dot = NULL;
    if (!g_self)
        return 0;
    n = GetModuleFileNameW(g_self, ini, (DWORD)cap);
    if (!n || n >= cap)
        return 0;
    for (i = 0; ini[i]; i++) {
        if (ini[i] == L'.')
            dot = ini + i;
    }
    if (!dot || (size_t)(dot - ini) + 5 > cap)
        return 0;
    dot[1] = L'i';
    dot[2] = L'n';
    dot[3] = L'i';
    dot[4] = 0;
    return 1;
}

static void read_ini(void)
{
    wchar_t ini[MAX_PATH];
    wchar_t val[128];
    size_t i;

    g_have_sha = 0;
    g_host[0] = 0;
    if (!ini_path(ini, MAX_PATH))
        return;

    GetPrivateProfileStringW(L"GdPathfind", L"Host", L"L2Server.exe", val, 64, ini);
    for (i = 0; val[i] && i < 63; i++)
        g_host[i] = val[i];
    g_host[i] = 0;

    GetPrivateProfileStringW(L"GdPathfind", L"HostSha256", L"", val, 128, ini);
    g_have_sha = parse_sha256(val, g_want_sha);

    GetPrivateProfileStringW(L"GdPathfind", L"GeoPathFind", L"true", val, 32, ini);
    g_click = ini_true(val);
    GetPrivateProfileStringW(L"GdPathfind", L"GeoPathFindAction", L"true", val, 32, ini);
    g_action = ini_true(val);
    g_budget = (int)GetPrivateProfileIntW(L"GdPathfind", L"PathFindBudget", 15000, ini);
    if (g_budget < 64)
        g_budget = 64;
    if (g_budget > MAX_NODES - 2)
        g_budget = MAX_NODES - 2;
    g_clearance = (int)GetPrivateProfileIntW(L"GdPathfind", L"WallClearance",
                                             CLEARANCE, ini);
    if (g_clearance < 0)
        g_clearance = 0;
    if (g_clearance > 64)
        g_clearance = 64;
    /* Corridor half-width tracks the offset (24 → fat 18, as before). */
    g_fat = (double)g_clearance * (FAT / (double)CLEARANCE);
    g_log = (int)GetPrivateProfileIntW(L"GdPathfind", L"GeoPathFindLog", 0, ini);
}

static int host_ok(void)
{
    wchar_t path[MAX_PATH];
    DWORD n = GetModuleFileNameW(NULL, path, MAX_PATH);
    if (!n || n >= MAX_PATH || !g_host[0])
        return 0;
    return wicmp(exe_basename(path), g_host) == 0;
}

static int hash_ok(void)
{
    wchar_t path[MAX_PATH];
    unsigned char got[32];
    DWORD n;
    int i, diff;
    if (!g_have_sha)
        return 0;
    n = GetModuleFileNameW(NULL, path, MAX_PATH);
    if (!n || n >= MAX_PATH)
        return 0;
    if (!sha256_file(path, got))
        return 0;
    diff = 0;
    for (i = 0; i < 32; i++)
        diff |= got[i] ^ g_want_sha[i];
    return diff == 0;
}

/* Last resort when A* did not finish: one geo neighbor closer to dest.
 * CMoveToTargetAction only steers if FindPath returns 1 — 0 and 2 both
 * walk straight at the target. */
static int greedy_step(void *geo, const FVector *start, const FVector *dest,
                       FVector *out, double hx, double hy, void *creature)
{
    const int dx8[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
    const int dy8[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    int i, sgx, sgy, tgx, tgy, best;
    float besth, h;
    FVector to, bestv;
    sgx = gx_of((int)start->x);
    sgy = gy_of((int)start->y);
    tgx = gx_of((int)dest->x);
    tgy = gy_of((int)dest->y);
    best = -1;
    besth = 1.0e30f;
    for (i = 0; i < 8; i++) {
        if (!step_ok(geo, start, sgx + dx8[i], sgy + dy8[i], &to))
            continue;
        if (world_blocks(creature, start, &to, 16.0))
            continue;
        h = octile(gx_of((int)to.x) - tgx, gy_of((int)to.y) - tgy);
        if (hx * (double)dx8[i] + hy * (double)dy8[i] < 0.0)
            h += REVERSE_COST;
        if (h < besth) {
            besth = h;
            bestv = to;
            best = i;
        }
    }
    if (best < 0)
        return 0;
    *out = bestv;
    return 1;
}

/* Slide along a mesh wall when geo still chords through it. Return 1 so
 * CMoveToTargetAction steers instead of beelining into the obstacle. */
static int side_step(void *geo, void *creature, const FVector *start,
                     const FVector *dest, FVector *out, int side)
{
    double dx, dy, len, inv, px, py;
    FVector p;
    int s, k;
    const double dist[2] = { SIDE_HOP, SIDE_HOP * 2.0 };

    if (!start || !dest || !out)
        return 0;
    dx = dest->x - start->x;
    dy = dest->y - start->y;
    len = sqrt(dx * dx + dy * dy);
    if (len < MIN_HOP)
        return 0;
    inv = 1.0 / len;
    px = -dy * inv;
    py = dx * inv;
    if (!side)
        side = 1;
    for (k = 0; k < 2; k++) {
        for (s = 0; s < 2; s++) {
            p = *start;
            p.x += (side > 0 ? px : -px) * dist[k];
            p.y += (side > 0 ? py : -py) * dist[k];
            if (dist2xy(start, &p) < MIN_HOP * MIN_HOP)
                continue;
            if (see_clear(geo, creature, start, &p, 16.0)) {
                *out = p;
                return 1;
            }
            side = -side;
        }
    }
    return 0;
}

static unsigned stick_slot(void *creature)
{
    uintptr_t k = (uintptr_t)creature;
    k ^= k >> 6;
    return (unsigned)(k % (uintptr_t)STICK_CAP);
}

static void stick_clear(void *creature)
{
    Stick *st;
    if (!creature || !g_stick_init)
        return;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->creature == creature) {
        st->valid = 0;
        st->path_n = 0;
        st->idx = 0;
        st->hx = 0.0;
        st->hy = 0.0;
        st->side = 0;
    }
    LeaveCriticalSection(&g_stick_cs);
}

static void stick_copy_path(Stick *st, Scratch *s, const FVector *dest,
                            const FVector *hop)
{
    int n, i, best;
    double b2, d2;
    st->path_n = 0;
    st->idx = 1;
    if (!s || s->path_n < 3 || dist2xy(&s->path[s->path_n - 1], dest) > DEST_MATCH)
        return;
    n = s->path_n;
    if (n > STICK_PATH) {
        memcpy(st->path, s->path, (STICK_PATH - 1) * sizeof(FVector));
        st->path[STICK_PATH - 1] = s->path[s->path_n - 1];
        n = STICK_PATH;
    } else {
        memcpy(st->path, s->path, n * sizeof(FVector));
    }
    st->path_n = n;
    best = 1;
    b2 = 1.0e300;
    for (i = 1; i < n - 1; i++) {
        d2 = dist2xy(&st->path[i], hop);
        if (d2 < b2) {
            b2 = d2;
            best = i;
        }
    }
    st->idx = best;
}

static int hop_side(const FVector *start, const FVector *dest, const FVector *hop)
{
    double c = (dest->x - start->x) * (hop->y - start->y) -
               (dest->y - start->y) * (hop->x - start->x);
    if (c > SIDE_DEAD)
        return 1;
    if (c < -SIDE_DEAD)
        return -1;
    return 0;
}

static void stick_drop_path(void *creature)
{
    Stick *st;
    if (!creature || !g_stick_init)
        return;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->creature == creature) {
        st->path_n = 0;
        st->idx = 0;
    }
    LeaveCriticalSection(&g_stick_cs);
}

static int stick_commit(void *creature, const FVector *dest, int *side,
                        FVector *origin)
{
    Stick *st;
    int ok = 0;
    *side = 0;
    if (!creature || !dest || !g_stick_init)
        return 0;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->valid && st->creature == creature &&
        dist2xy(&st->dest, dest) <= DEST_MATCH) {
        *side = st->side;
        if (origin)
            *origin = st->origin;
        ok = 1;
    }
    LeaveCriticalSection(&g_stick_cs);
    return ok;
}

static int hop_committed(void *creature, const FVector *start,
                         const FVector *dest, const FVector *hop)
{
    int side, hs;
    FVector origin;
    if (!start || !dest || !hop)
        return 0;
    if (dist2xy(start, hop) < MIN_HOP * MIN_HOP)
        return 0;
    if (!stick_commit(creature, dest, &side, &origin) || !side)
        return 1;
    hs = hop_side(&origin, dest, hop);
    if (hs && hs != side)
        return 0;
    return 1;
}

static int pick_hop(void *geo, FVector *path, int n, FVector *out,
                    void *creature, const FVector *start, const FVector *dest)
{
    int i, side, hs;
    FVector origin;
    if (first_corner(geo, path, n, out, creature) &&
        hop_committed(creature, start, dest, out))
        return 1;
    if (!stick_commit(creature, dest, &side, &origin) || !side || n < 3)
        return 0;
    for (i = 1; i < n - 1; i++) {
        if (dist2xy(start, &path[i]) < MIN_HOP * MIN_HOP)
            continue;
        hs = hop_side(&origin, dest, &path[i]);
        if (hs && hs != side)
            continue;
        if (!see_clear(geo, creature, start, &path[i], 16.0))
            continue;
        *out = path[i];
        return 1;
    }
    return 0;
}

static void stick_save(void *creature, const FVector *start, const FVector *dest,
                       const FVector *hop, Scratch *s)
{
    Stick *st;
    int keep_side = 0;
    FVector keep_origin;
    if (!creature || !start || !dest || !hop || !g_stick_init)
        return;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->valid && st->creature == creature &&
        dist2xy(&st->dest, dest) <= DEST_MATCH && st->side != 0) {
        keep_side = st->side;
        keep_origin = st->origin;
    }
    st->creature = creature;
    st->dest = *dest;
    st->hop = *hop;
    st->hx = hop->x - start->x;
    st->hy = hop->y - start->y;
    st->best = 1.0e9;
    st->valid = 1;
    if (keep_side) {
        st->side = keep_side;
        st->origin = keep_origin;
    } else {
        st->origin = *start;
        st->side = hop_side(start, dest, hop);
    }
    stick_copy_path(st, s, dest, hop);
    LeaveCriticalSection(&g_stick_cs);
}

static void stick_update_hop(void *creature, const FVector *start,
                             const FVector *hop, int idx, double best)
{
    Stick *st;
    if (!creature || !start || !hop || !g_stick_init)
        return;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->creature == creature && st->valid) {
        st->hop = *hop;
        st->idx = idx;
        st->hx = hop->x - start->x;
        st->hy = hop->y - start->y;
        st->best = best;
    }
    LeaveCriticalSection(&g_stick_cs);
}

static void stick_heading(void *creature, const FVector *dest, double *hx,
                          double *hy)
{
    Stick *st;
    *hx = 0.0;
    *hy = 0.0;
    if (!creature || !dest || !g_stick_init)
        return;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->creature == creature && dist2xy(&st->dest, dest) <= DEST_MATCH &&
        st->valid) {
        *hx = st->hx;
        *hy = st->hy;
    }
    LeaveCriticalSection(&g_stick_cs);
}

/* Hold the issued hop until the pawn is on it. Lookahead still FindPaths
 * ~150ms early so the tick does not expire on the vertex; switching hops
 * at lead_dist cut the corner and weaved. */
static int stick_follow(void *geo, void *creature, const FVector *start,
                        const FVector *dest, FVector *out)
{
    Stick local;
    Stick *st;
    FVector tmp[STICK_PATH];
    int i, n, best, have = 0;
    double d;

    if (!creature || !start || !dest || !out || !g_stick_init)
        return 0;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->valid && st->creature == creature &&
        dist2xy(&st->dest, dest) <= DEST_MATCH) {
        local = *st;
        have = 1;
    }
    LeaveCriticalSection(&g_stick_cs);
    if (!have)
        return 0;

    d = sqrt(dist2xy(start, &local.hop));
    if (dist2xy(&local.hop, dest) < ARRIVED * ARRIVED) {
        stick_drop_path(creature);
        return 0;
    }
    if (d < local.best)
        local.best = d;
    if (d > local.best + STICK_PASS && d > ARRIVED) {
        stick_drop_path(creature);
        return 0;
    }

    if (d > ARRIVED) {
        if (world_blocks(creature, start, &local.hop, 16.0)) {
            stick_drop_path(creature);
            return 0;
        }
        if (!los(geo, start, &local.hop, NULL)) {
            if (d > local.best + STICK_PASS) {
                stick_drop_path(creature);
                return 0;
            }
        }
        stick_update_hop(creature, start, &local.hop, local.idx, local.best);
        *out = local.hop;
        return 1;
    }

    if (local.path_n >= 3) {
        best = local.idx;
        if (best < 1)
            best = 1;
        while (best < local.path_n - 1 &&
               dist2xy(start, &local.path[best]) < ARRIVED * ARRIVED)
            best++;
        if (best >= local.path_n - 1) {
            stick_drop_path(creature);
            return 0;
        }
        tmp[0] = *start;
        n = 1;
        for (i = best; i < local.path_n && n < STICK_PATH; i++)
            tmp[n++] = local.path[i];
        if (first_corner(geo, tmp, n, out, creature) &&
            hop_committed(creature, start, dest, out)) {
            stick_update_hop(creature, start, out, best, 1.0e9);
            return 1;
        }
    }

    if (d > MIN_HOP && los(geo, start, &local.hop, NULL) &&
        hop_committed(creature, start, dest, &local.hop)) {
        stick_update_hop(creature, start, &local.hop, local.idx, local.best);
        *out = local.hop;
        return 1;
    }
    stick_drop_path(creature);
    return 0;
}

/* Stock NeedMove is XY range only. Bow/talk then OnEnds at attack range
 * through a wall. Keep moving until geo corridor AND world mesh to the
 * target are both clear. */
static unsigned char FASTCALL Hook_NeedMove(void *creature, void *target,
                                            double range)
{
    unsigned char need;
    void *geo, **vt, *share;
    FVector a, b, tmp;
    GetPos_fn getpos;
    double dest_r;

    if (!g_orig_need)
        return 1;
    need = g_orig_need(creature, target, range);
    if (need)
        return need;
    if (!g_action || !creature || !target)
        return 0;
    geo = geo_ptr();
    if (!geo)
        return 0;
    share = *(void **)((char *)creature + OFF_CREATURE_SHARE);
    if (share)
        a = *(FVector *)((char *)share + 8);
    else {
        vt = *(void ***)creature;
        if (!vt)
            return 0;
        getpos = (GetPos_fn)vt[0x4F8 / 8];
        if (!getpos)
            return 0;
        getpos(creature, &tmp);
        a = tmp;
    }
    vt = *(void ***)target;
    if (!vt)
        return 0;
    getpos = (GetPos_fn)vt[0x4F8 / 8];
    if (!getpos)
        return 0;
    getpos(target, &tmp);
    b = tmp;
    if (dist2xy(&a, &b) < LOS_CLOSE * LOS_CLOSE)
        return 0;
    dest_r = creature_radius(target);
    if (dest_r < 8.0)
        dest_r = 8.0;
    if (see_clear(geo, creature, &a, &b, dest_r))
        return 0;
    return 1;
}

static int geo_enabled_for(uintptr_t ret)
{
    unsigned rva;
    if (!g_image || ret < g_image)
        return g_click;
    rva = (unsigned)(ret - g_image);
    if ((rva >= RVA_TARGETACTION_LO && rva < RVA_TARGETACTION_HI) ||
        (rva >= RVA_TARGET_VEHICLE_LO && rva < RVA_TARGET_VEHICLE_HI))
        return g_action;
    return g_click;
}

static int FASTCALL Hook_FindPath(
    void *world, const FVector *start, const FVector *dest, FVector *out,
    unsigned budget, void *creature)
{
    void *geo;
    FVector last;
    Scratch *s;
    int n;
    double hx, hy;
    if (!g_orig)
        return 2;
    if (!geo_enabled_for(PF_RETURN_ADDR()))
        return g_orig(world, start, dest, out, budget, creature);
    geo = geo_ptr();
    if (!geo || !start || !dest || !out)
        return g_orig(world, start, dest, out, budget, creature);
    if (see_clear(geo, creature, start, dest, 16.0)) {
        stick_clear(creature);
        if (!los(geo, start, dest, &last))
            return g_orig(world, start, dest, out, budget, creature);
        *out = last;
        return 0;
    }
    if (stick_follow(geo, creature, start, dest, out) &&
        hop_committed(creature, start, dest, out)) {
        if (g_log)
            OutputDebugStringW(L"GdPathfind: stick\n");
        return 1;
    }
    s = scratch_get();
    if (s && continue_path(geo, s, start, dest, creature, out) &&
        hop_committed(creature, start, dest, out)) {
        stick_save(creature, start, dest, out, s);
        if (g_log)
            OutputDebugStringW(L"GdPathfind: continue\n");
        return 1;
    }
    hx = 0.0;
    hy = 0.0;
    stick_heading(creature, dest, &hx, &hy);
    n = astar(geo, start, dest, g_budget, hx, hy, creature);
    s = scratch_get();
    if (n >= 2 && s &&
        pick_hop(geo, s->path, s->path_n, out, creature, start, dest)) {
        stick_save(creature, start, dest, out, s);
    if (g_log)
        OutputDebugStringW(L"GdPathfind: routed\n");
        return 1;
    }
    /* Pathnode fallback only if it also returns a waypoint. Return 0 here
     * makes CMoveToTargetAction walk a straight line at the NPC/mob. */
    n = g_orig(world, start, dest, out, budget, creature);
    if (n == 1 && hop_committed(creature, start, dest, out) &&
        !world_blocks(creature, start, out, 16.0)) {
        stick_save(creature, start, dest, out, NULL);
        return 1;
    }
    if (greedy_step(geo, start, dest, out, hx, hy, creature) &&
        dist2xy(start, out) >= MIN_HOP * MIN_HOP) {
        if (hop_committed(creature, start, dest, out))
            stick_save(creature, start, dest, out, NULL);
        if (g_log)
            OutputDebugStringW(L"GdPathfind: greedy\n");
        return 1;
    }
    {
        int side = 0;
        stick_commit(creature, dest, &side, NULL);
        if (side_step(geo, creature, start, dest, out, side) &&
            dist2xy(start, out) >= MIN_HOP * MIN_HOP) {
            stick_save(creature, start, dest, out, NULL);
            if (g_log)
                OutputDebugStringW(L"GdPathfind: side\n");
            return 1;
        }
    }
    /* Keep heading/side so the next tick does not flip around a post. */
    return 2;
}

/* Pull the next SetMoving in to LEAD_MS before the waypoint so FindPath
 * runs while still moving, not on arrival. Long stretches keep 800ms ticks. */
static void shorten_waypoint_tick(void *action, const FVector *from,
                                  const FVector *to, double speed)
{
    double dx, dy, dist, remain_ms;
    int dur, want;
    int *pdur;
    if (!action || !from || !to)
        return;
    if (!*((unsigned char *)action + OFF_WAYPOINT_FLAG))
        return;
    if (!(speed > 40.0) || speed > 2000.0)
        return;
    dx = to->x - from->x;
    dy = to->y - from->y;
    dist = sqrt(dx * dx + dy * dy);
    remain_ms = dist * 1000.0 / speed;
    if (remain_ms <= (double)LEAD_MS)
        return;
    if (remain_ms >= MOVE_TICK_SEC * 1000.0 + (double)LEAD_MS)
        return;
    want = (int)(remain_ms - (double)LEAD_MS);
    if (want < MIN_TICK_MS)
        want = MIN_TICK_MS;
    pdur = (int *)((char *)action + OFF_DURATION);
    dur = *pdur;
    if (want < dur)
        *pdur = want;
}

static void FASTCALL Hook_CalcMidDest(
    void *action, const FVector *from, FVector *to, double speed,
    FVector *out_mid, int *out_dur, unsigned char *flag7,
    unsigned char *flag8, unsigned char unk, void *creature)
{
    if (g_orig_calcmid)
        g_orig_calcmid(action, from, to, speed, out_mid, out_dur, flag7, flag8,
                       unk, creature);
    shorten_waypoint_tick(action, from, to, speed);
}

static void *alloc_near_exe(uintptr_t base, size_t n)
{
    MEMORY_BASIC_INFORMATION mbi;
    unsigned char *q = (unsigned char *)base;
    void *cave;
    uintptr_t a;

    memset(&mbi, 0, sizeof mbi);
    while (VirtualQuery(q, &mbi, sizeof mbi) &&
           mbi.AllocationBase == (void *)base)
        q = (unsigned char *)mbi.BaseAddress + mbi.RegionSize;
    cave = VirtualAlloc(q, n, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE);
    if (cave)
        return cave;
    a = ((uintptr_t)q + 0xFFFFu) & ~(uintptr_t)0xFFFF;
    for (; a < base + 0x70000000u; a += 0x10000) {
        cave = VirtualAlloc((void *)a, n, MEM_RESERVE | MEM_COMMIT,
                            PAGE_EXECUTE_READWRITE);
        if (cave)
            return cave;
    }
    return NULL;
}

/* Replace COMISD xmm1, [1.0] with call stub; JBE that follows is unchanged.
 * At this site XMM1 is remaining XY dist^2 and XMM7 is already pawn speed. */
static int patch_move_lookahead(uintptr_t base)
{
    unsigned char *p = (unsigned char *)(base + RVA_MOVE_LOOKAHEAD);
    unsigned char *stub;
    DWORD old;
    intptr_t rel64;
    int rel;
    double tick = LEAD_SEC;
    static const unsigned char code[] = {
        0xF2, 0x0F, 0x10, 0xC7,             /* movsd xmm0, xmm7 */
        0xF2, 0x0F, 0x59, 0x05, 12, 0, 0, 0, /* mulsd xmm0, [rip+12] */
        0xF2, 0x0F, 0x59, 0xC0,             /* mulsd xmm0, xmm0 */
        0x66, 0x0F, 0x2F, 0xC8,             /* comisd xmm1, xmm0 */
        0xC3                                /* ret */
    };
    if (p[0] != 0x66 || p[1] != 0x0F || p[2] != 0x2F || p[3] != 0x0D)
        return 0;
    stub = (unsigned char *)alloc_near_exe(base, 64);
    if (!stub)
        return 0;
    memcpy(stub, code, sizeof code);
    memcpy(stub + 24, &tick, 8);
    rel64 = (intptr_t)stub - (intptr_t)(p + 5);
    rel = (int)rel64;
    if (rel64 != (intptr_t)rel)
        return 0;
    if (!VirtualProtect(p, 8, PAGE_EXECUTE_READWRITE, &old))
        return 0;
    p[0] = 0xE8;
    memcpy(p + 1, &rel, 4);
    p[5] = 0x90;
    p[6] = 0x90;
    p[7] = 0x90;
    VirtualProtect(p, 8, old, &old);
    FlushInstructionCache(GetCurrentProcess(), p, 8);
    FlushInstructionCache(GetCurrentProcess(), stub, 32);
    return 1;
}

static int patch_match(uintptr_t base, unsigned rva, const unsigned char *want,
                       const unsigned char *repl, size_t n)
{
    unsigned char *p = (unsigned char *)(base + rva);
    DWORD old;
    size_t i;
    for (i = 0; i < n; i++) {
        if (p[i] != want[i])
            return 0;
    }
    if (!VirtualProtect(p, (DWORD)n, PAGE_EXECUTE_READWRITE, &old))
        return 0;
    memcpy(p, repl, n);
    VirtualProtect(p, (DWORD)n, old, &old);
    FlushInstructionCache(GetCurrentProcess(), p, n);
    return 1;
}

/* Users used to skip FindPath on talk/attack and get MoveToPawn (beeline).
 * GeoPathFindAction forces the NPC FindPath branch. MoveToPawn only when
 * geo AND world mesh to the target are already clear. Do not set
 * CMoveAction's +0x89 here — that shortens the last tick and
 * CMoveToTargetAction then finishes at the first waypoint.
 * OnTick: stock OnEnds when +0x6d (hop closer than ~750ms). Jump to the
 * SetMoving path instead; in-range SetMoving still returns 0 and OnEnds. */
static int patch_target_moves(uintptr_t base)
{
    static const unsigned char jz_want[] = {0x0F, 0x84, 0xD6, 0x02, 0x00, 0x00};
    static const unsigned char jz_repl[] = {0xE9, 0xD7, 0x02, 0x00, 0x00, 0x90};
    static const unsigned char jnz_set[] = {0x75, 0x3D};
    static const unsigned char jnz_on[] = {0x75, 0x35};
    static const unsigned char nop2[] = {0x90, 0x90};
    /* CMP [RBP+0x6d],0 / JZ SetMoving → JMP SetMoving */
    static const unsigned char last_want[] = {0x80, 0x7D, 0x6D, 0x00, 0x74, 0x22};
    static const unsigned char last_repl[] = {0xEB, 0x26, 0x90, 0x90, 0x90, 0x90};

    if (!patch_match(base, RVA_TARGET_USER_JZ, jz_want, jz_repl, 6))
        return 0;
    patch_match(base, RVA_TARGET_INRANGE_JNZ, jnz_set, nop2, 2);
    patch_match(base, RVA_ONSTART_INRANGE_JNZ, jnz_on, nop2, 2);
    if (!patch_match(base, RVA_TARGET_ONTICK_LAST, last_want, last_repl, 6))
        return 0;
    return 1;
}

static int install_hook(void)
{
    unsigned char *target;
    DWORD old;
    uintptr_t base = (uintptr_t)GetModuleHandleW(NULL);
    uintptr_t back;
    g_image = base;
    g_ms = (MoveStraight3_fn)(base + RVA_MOVESTRAIGHT3);
    g_getmgr = (GetMgr_fn)(base + RVA_GETMGR);
    g_checkcol = (CheckCollision_fn)(base + RVA_CHECKCOLLISION);
    target = (unsigned char *)(base + RVA_FINDPATH);
    memcpy(g_tramp, target, STOLEN);
    g_tramp[STOLEN + 0] = 0xFF;
    g_tramp[STOLEN + 1] = 0x25;
    g_tramp[STOLEN + 2] = 0x00;
    g_tramp[STOLEN + 3] = 0x00;
    g_tramp[STOLEN + 4] = 0x00;
    g_tramp[STOLEN + 5] = 0x00;
    back = (uintptr_t)target + STOLEN;
    memcpy(g_tramp + STOLEN + 6, &back, 8);
    g_orig = (FindPath_fn)(void *)g_tramp;
    if (!VirtualProtect(g_tramp, sizeof(g_tramp), PAGE_EXECUTE_READWRITE, &old))
        return 0;
    FlushInstructionCache(GetCurrentProcess(), g_tramp, sizeof(g_tramp));
    if (!VirtualProtect(target, 16, PAGE_EXECUTE_READWRITE, &old))
        return 0;
    {
        unsigned char jmp[16];
        uintptr_t hook = (uintptr_t)&Hook_FindPath;
        memset(jmp, 0x90, 16);
        jmp[0] = 0xFF;
        jmp[1] = 0x25;
        jmp[2] = 0x00;
        jmp[3] = 0x00;
        jmp[4] = 0x00;
        jmp[5] = 0x00;
        memcpy(jmp + 6, &hook, 8);
        memcpy(target, jmp, 16);
    }
    VirtualProtect(target, 16, old, &old);
    FlushInstructionCache(GetCurrentProcess(), target, 16);
    if (g_click) {
        unsigned char *mid = (unsigned char *)(base + RVA_CALCMIDDEST);
        patch_move_lookahead(base);
        memcpy(g_tramp_mid, mid, STOLEN_MID);
        g_tramp_mid[STOLEN_MID + 0] = 0xFF;
        g_tramp_mid[STOLEN_MID + 1] = 0x25;
        g_tramp_mid[STOLEN_MID + 2] = 0x00;
        g_tramp_mid[STOLEN_MID + 3] = 0x00;
        g_tramp_mid[STOLEN_MID + 4] = 0x00;
        g_tramp_mid[STOLEN_MID + 5] = 0x00;
        back = (uintptr_t)mid + STOLEN_MID;
        memcpy(g_tramp_mid + STOLEN_MID + 6, &back, 8);
        g_orig_calcmid = (CalcMidDest_fn)(void *)g_tramp_mid;
        if (VirtualProtect(g_tramp_mid, sizeof(g_tramp_mid), PAGE_EXECUTE_READWRITE,
                           &old)) {
            FlushInstructionCache(GetCurrentProcess(), g_tramp_mid,
                                  sizeof(g_tramp_mid));
            if (VirtualProtect(mid, STOLEN_MID, PAGE_EXECUTE_READWRITE, &old)) {
                unsigned char jmp[STOLEN_MID];
                uintptr_t hook = (uintptr_t)&Hook_CalcMidDest;
                memset(jmp, 0x90, STOLEN_MID);
                jmp[0] = 0xFF;
                jmp[1] = 0x25;
                jmp[2] = 0x00;
                jmp[3] = 0x00;
                jmp[4] = 0x00;
                jmp[5] = 0x00;
                memcpy(jmp + 6, &hook, 8);
                memcpy(mid, jmp, STOLEN_MID);
                VirtualProtect(mid, STOLEN_MID, old, &old);
                FlushInstructionCache(GetCurrentProcess(), mid, STOLEN_MID);
            }
        }
    }
    if (g_action) {
        unsigned char *need = (unsigned char *)(base + RVA_NEEDMOVE);
        patch_target_moves(base);
        memcpy(g_tramp_need, need, STOLEN_NEED);
        g_tramp_need[STOLEN_NEED + 0] = 0xFF;
        g_tramp_need[STOLEN_NEED + 1] = 0x25;
        g_tramp_need[STOLEN_NEED + 2] = 0x00;
        g_tramp_need[STOLEN_NEED + 3] = 0x00;
        g_tramp_need[STOLEN_NEED + 4] = 0x00;
        g_tramp_need[STOLEN_NEED + 5] = 0x00;
        back = (uintptr_t)need + STOLEN_NEED;
        memcpy(g_tramp_need + STOLEN_NEED + 6, &back, 8);
        g_orig_need = (NeedMove_fn)(void *)g_tramp_need;
        if (VirtualProtect(g_tramp_need, sizeof(g_tramp_need),
                           PAGE_EXECUTE_READWRITE, &old)) {
            FlushInstructionCache(GetCurrentProcess(), g_tramp_need,
                                  sizeof(g_tramp_need));
            if (VirtualProtect(need, STOLEN_NEED, PAGE_EXECUTE_READWRITE,
                               &old)) {
                unsigned char jmp[STOLEN_NEED];
                uintptr_t hook = (uintptr_t)&Hook_NeedMove;
                memset(jmp, 0x90, STOLEN_NEED);
                jmp[0] = 0xFF;
                jmp[1] = 0x25;
                jmp[2] = 0x00;
                jmp[3] = 0x00;
                jmp[4] = 0x00;
                jmp[5] = 0x00;
                memcpy(jmp + 6, &hook, 8);
                memcpy(need, jmp, STOLEN_NEED);
                VirtualProtect(need, STOLEN_NEED, old, &old);
                FlushInstructionCache(GetCurrentProcess(), need, STOLEN_NEED);
            }
        }
    }
    return 1;
}

static DWORD WINAPI init_thread(LPVOID p)
{
    (void)p;
    Sleep(200);
    read_ini();
    if (!host_ok() || !hash_ok()) {
        OutputDebugStringW(L"GdPathfind: host or hash mismatch, idle\n");
        return 0;
    }
    if (!g_click && !g_action) {
        OutputDebugStringW(L"GdPathfind: GeoPathFind and GeoPathFindAction off, idle\n");
        return 0;
    }
    if (install_hook()) {
        InterlockedExchange(&g_ready, 1);
        if (g_log)
            OutputDebugStringW(L"GdPathfind: hook installed\n");
    }
    return 0;
}

BOOL WINAPI DllMain(HINSTANCE inst, DWORD reason, LPVOID res)
{
    (void)res;
    if (reason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(inst);
        g_self = inst;
        InitializeCriticalSection(&g_stick_cs);
        InterlockedExchange(&g_stick_init, 1);
        g_tls_idx = TlsAlloc();
        if (g_tls_idx == TLS_OUT_OF_INDEXES) {
            InterlockedExchange(&g_stick_init, 0);
            DeleteCriticalSection(&g_stick_cs);
            return FALSE;
        }
        CreateThread(NULL, 0, init_thread, NULL, 0, NULL);
    } else if (reason == DLL_PROCESS_DETACH) {
        if (g_tls_idx != TLS_OUT_OF_INDEXES)
            TlsFree(g_tls_idx);
        if (InterlockedExchange(&g_stick_init, 0))
            DeleteCriticalSection(&g_stick_cs);
    }
    return TRUE;
}
