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
 *   GeoPathFindLog=0          (CLog::Add; console + L2LogD log\system)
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
 * Attack uses a chest-height (SIGHT_Z) thin ray so a slope between the
 * pawn and the NPC is not treated as a clear shot.
 */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <bcrypt.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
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
#define DOWN_STEP          32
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
#define RVA_CLOG_ADD           0x371ACCu /* CLog::Add(LogType, wchar_t *, ...) */
#define VA_WORLDPLANE          0x2E1F10C0ull
#define VA_CLOG                0x0DE3B340ull
#define LOG_IN                 0 /* console + L2LogD CLogCli (log\system) */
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
#define CLOSE_DIST         96.0
#define HOP_MAX            256.0
#define HOP_DETOUR         48.0
#define HOP_GRADE          0.70 /* tan(35°); UE2 MINFLOORZ 0.7 ≈ 45° */
#define FAIL_MS            1000
#define CORNER_SKIP        32.0
#define LOS_CLOSE          8.0
#define STICK_CAP          64
#define STICK_PATH         1024
#define STICK_PASS         32.0
#define SIDE_HOP           48.0
/* Chest-height mesh ray for bow/skill LOS. Feet-to-feet clips a slope. */
#define SIGHT_Z            40.0
/* Geo A* is local. Longer clicks use pathnode (17:22 5km clicks burned
 * 150–278ms × many retries then 4s stuck). */
#define GEO_RANGE          1536.0
#define LOCAL_ASTAR        2500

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
typedef void (*CLogAdd_fn)(void *self, int type, const wchar_t *fmt, ...);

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
static CLogAdd_fn g_clog_add;
static DWORD g_tls_idx = TLS_OUT_OF_INDEXES;
static volatile LONG g_ready;
static HINSTANCE g_self;
static uintptr_t g_image;
static int g_click = 1;
static int g_action = 1;
static int g_npc_geo;
static int g_budget = 8000;
static int g_npc_budget = 2000;
static int g_clearance = CLEARANCE;
static double g_fat = FAT;
static int g_log;
static LARGE_INTEGER g_qpfreq;
static volatile LONG g_pf_n;
static volatile LONG g_pf_slow;
static volatile LONG g_pf_astar_n;
static volatile LONG g_pf_max_us;
static volatile LONG g_pf_astar_max_us;
static volatile LONG g_pf_user;
static volatile LONG g_pf_npc;
static volatile LONG64 g_pf_sum_us;
static volatile LONG64 g_pf_astar_sum_us;
static DWORD g_pf_flush_tick;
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
    DWORD block_until;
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

/* Same vt+0x168 IsUser that CMoveToTargetAction uses. */
static int creature_is_user(void *obj)
{
    void **vt;
    if (!obj)
        return 0;
    vt = *(void ***)obj;
    if (!vt || !vt[0x168 / 8])
        return 0;
    return ((unsigned char (FASTCALL *)(void *))vt[0x168 / 8])(obj) ? 1 : 0;
}

static int creature_log_id(void *obj)
{
    int id = creature_id(obj);
    if (id)
        return id;
    if (!obj)
        return 0;
    return (int)((uintptr_t)obj >> 4);
}

static long qpc_us(const LARGE_INTEGER *a, const LARGE_INTEGER *b)
{
    double dt;
    if (!g_qpfreq.QuadPart)
        return 0;
    dt = (double)(b->QuadPart - a->QuadPart) * 1000000.0 /
         (double)g_qpfreq.QuadPart;
    if (dt < 0.0)
        return 0;
    if (dt > 2000000000.0)
        return 2000000000;
    return (long)dt;
}

static void pf_max(volatile LONG *slot, LONG v)
{
    LONG cur;
    do {
        cur = *slot;
        if (v <= cur)
            return;
    } while (InterlockedCompareExchange(slot, v, cur) != cur);
}

static void clog_print(const wchar_t *msg)
{
    if (!g_clog_add || !msg || !msg[0])
        return;
    g_clog_add((void *)(uintptr_t)VA_CLOG, LOG_IN, L"%s", msg);
}

static void pf_note(void *creature, const wchar_t *kind, int ret, long tot_us,
                    long astar_us, int expn, int pathn, int action,
                    const FVector *start, const FVector *dest, const FVector *hop)
{
    wchar_t buf[512];
    LONG n;
    DWORD now;
    int user, slow, detail, id;
    int dx, dy;
    long dxy, hxy;

    if (!g_log)
        return;
    if (!kind)
        kind = L"?";
    user = creature_is_user(creature);
    if (user)
        InterlockedIncrement(&g_pf_user);
    else
        InterlockedIncrement(&g_pf_npc);
    n = InterlockedIncrement(&g_pf_n);
    InterlockedAdd64(&g_pf_sum_us, tot_us);
    pf_max(&g_pf_max_us, tot_us);
    if (astar_us > 0) {
        InterlockedIncrement(&g_pf_astar_n);
        InterlockedAdd64(&g_pf_astar_sum_us, astar_us);
        pf_max(&g_pf_astar_max_us, astar_us);
    }
    slow = (tot_us >= 2000 || astar_us >= 1000 ||
            (expn > 0 && expn >= g_budget));
    if (slow)
        InterlockedIncrement(&g_pf_slow);
    /* Fast NPC ticks are noise. Every user hop (except open-field
     * straight) plus any slow search — that is weave / budget. */
    detail = slow || (user && kind[0] &&
                      wicmp(kind, L"straight") != 0 &&
                      wicmp(kind, L"stock") != 0 &&
                      wicmp(kind, L"none") != 0);
    if (detail) {
        id = creature_log_id(creature);
        dxy = 0;
        hxy = 0;
        if (start && dest) {
            dx = (int)(dest->x - start->x);
            dy = (int)(dest->y - start->y);
            dxy = (long)(sqrt((double)dx * (double)dx + (double)dy * (double)dy) + 0.5);
        }
        if (start && hop && ret != 2) {
            dx = (int)(hop->x - start->x);
            dy = (int)(hop->y - start->y);
            hxy = (long)(sqrt((double)dx * (double)dx + (double)dy * (double)dy) + 0.5);
        }
        if (start && dest && hop && ret != 2) {
            swprintf(buf, 512,
                     L"GdPathfind: %s %s %s id=%d ret=%d tot=%ldus astar=%ldus "
                     L"exp=%d path=%d d=%ld hd=%ld from=%d,%d,%d dest=%d,%d,%d "
                     L"hop=%d,%d,%d",
                     kind, user ? L"user" : L"npc",
                     action ? L"atk" : L"click", id, ret, tot_us, astar_us,
                     expn, pathn, dxy, hxy,
                     (int)start->x, (int)start->y, (int)start->z,
                     (int)dest->x, (int)dest->y, (int)dest->z,
                     (int)hop->x, (int)hop->y, (int)hop->z);
        } else if (start && dest) {
            swprintf(buf, 512,
                     L"GdPathfind: %s %s %s id=%d ret=%d tot=%ldus astar=%ldus "
                     L"exp=%d path=%d d=%ld from=%d,%d,%d dest=%d,%d,%d",
                     kind, user ? L"user" : L"npc",
                     action ? L"atk" : L"click", id, ret, tot_us, astar_us,
                     expn, pathn, dxy,
                     (int)start->x, (int)start->y, (int)start->z,
                     (int)dest->x, (int)dest->y, (int)dest->z);
        } else {
            swprintf(buf, 512,
                     L"GdPathfind: %s %s ret=%d tot=%ldus astar=%ldus exp=%d",
                     kind, user ? L"user" : L"npc", ret, tot_us, astar_us, expn);
        }
        clog_print(buf);
    }
    now = GetTickCount();
    if (n == 1)
        g_pf_flush_tick = now;
    if ((n % 50) != 0 && now - g_pf_flush_tick < 5000)
        return;
    g_pf_flush_tick = now;
    {
        LONG nn = g_pf_n, na = g_pf_astar_n, ns = g_pf_slow;
        LONG nuser = g_pf_user, nnpc = g_pf_npc;
        LONG mx = g_pf_max_us, amx = g_pf_astar_max_us;
        LONG64 sum = g_pf_sum_us, asum = g_pf_astar_sum_us;
        long avg = nn ? (long)(sum / nn) : 0;
        long aavg = na ? (long)(asum / na) : 0;
        swprintf(buf, 512,
                 L"GdPathfind: n=%ld avg=%ldus max=%ldus astar_n=%ld "
                 L"astar_avg=%ldus astar_max=%ldus slow=%ld user=%ld npc=%ld",
                 nn, avg, mx, na, aavg, amx, ns, nuser, nnpc);
        clog_print(buf);
    }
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

/* Dest sits closer to a geo wall than WallClearance. Probes 8 dirs. */
static int wall_within_clearance(void *geo, const FVector *p)
{
    const int dx8[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
    const int dy8[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    FVector to, last;
    double cap, dx, dy, lim;
    int i;

    if (!geo || !p || g_clearance < 1)
        return 0;
    cap = (double)g_clearance;
    lim = cap - 2.0;
    if (lim < 4.0)
        lim = 4.0;
    for (i = 0; i < 8; i++) {
        to = *p;
        to.x += (double)dx8[i] * cap;
        to.y += (double)dy8[i] * cap;
        last = to;
        if (!move3(geo, p, &to, cap + 8.0, &last))
            return 1;
        dx = last.x - p->x;
        dy = last.y - p->y;
        if (dx * dx + dy * dy < lim * lim)
            return 1;
    }
    return 0;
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
                    int sgx, int sgy, int goal, int append_dest, int wall_dest)
{
    int chain[PATH_CAP];
    int cn = 0, u = goal, k, n;
    int tgx, tgy, skip_close, near_cells;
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
    near_cells = (g_clearance + 15) >> 4;
    if (near_cells < 1)
        near_cells = 1;
    s->path[0] = *start;
    n = 1;
    {
        int sox = 0, soy = 0;
        for (k = cn - 2; k >= 0 && n < PATH_CAP - 1; k--) {
            Node *nd = &s->nodes[chain[k]];
            int adx, ady, off, nx, ny;
            adx = nd->gx - sgx;
            if (adx < 0)
                adx = -adx;
            ady = nd->gy - sgy;
            if (ady < 0)
                ady = -ady;
            if (skip_close && n == 1 && adx + ady < 2 && k > 0)
                continue;
            off = g_clearance;
            if (chebyshev(nd->gx, nd->gy, tgx, tgy) <= near_cells)
                off = 0;
            /* Click on a wall edge: the last hop must not be pushed off dest. */
            if (wall_dest && k == 0)
                off = 0;
            nx = nd->ox;
            ny = nd->oy;
            /* Keep one wall-push side along the polyline. Flipping ox/oy
             * every few cells is the wall weave. */
            if (sox || soy) {
                if ((nx == 0 && ny == 0) || nx * sox + ny * soy < 0) {
                    nx = sox;
                    ny = soy;
                }
            }
            if (nx || ny) {
                sox = nx;
                soy = ny;
            }
            s->path[n].x = (double)(cx_of(nd->gx) + nx * off);
            s->path[n].y = (double)(cy_of(nd->gy) + ny * off);
            s->path[n].z = (double)nd->z;
            n++;
        }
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
    int i, goal = -1, nwall = 0, reached = 0;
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
            reached = 1;
            break;
        }
        /* Thin LOS from the start-side of a post chords along its face.
         * Finish only when dest is fat-clear from here. Skip this while
         * hugging a wall — dest is almost never fat-clear, and the extra
         * rays dominate the budget. */
        if (un->ox == 0 && un->oy == 0) {
            int adx = un->gx - sgx, ady = un->gy - sgy;
            if (adx < 0)
                adx = -adx;
            if (ady < 0)
                ady = -ady;
            if (u != 0 && adx + ady >= 2 && los(geo, &from, dest, NULL) &&
                fat_los(geo, &from, dest) &&
                !world_blocks(creature, &from, dest, 16.0)) {
                goal = u;
                reached = 1;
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
            if (u != 0 && (un->ox || un->oy)) {
                if ((px == 0 && py == 0) ||
                    px * un->ox + py * un->oy < 0) {
                    px = un->ox;
                    py = un->oy;
                }
            }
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
    /* Partial A* used to append dest anyway. continue_path then walked
     * that fake tail downhill (16:05 path=145 after exp=15000). */
    return fill_path(s, start, dest, sgx, sgy, goal, reached,
                     wall_within_clearance(geo, dest));
}

static double dist2xy(const FVector *a, const FVector *b)
{
    double dx = a->x - b->x, dy = a->y - b->y;
    return dx * dx + dy * dy;
}

/* Mesh ray used by SetMoving / walk hops. Hit within dest_r of dest is the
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

/* Hop issuance. world_blocks slack 16 treated a lip hit 10–15u before dest
 * as "arrived" — close hop onto -114728,256920,-1136 then client snap. */
static int mesh_clips(void *creature, const FVector *a, const FVector *b)
{
    FVector hit;
    double r, dz;
    int id;

    if (!g_checkcol || !creature || !a || !b)
        return 0;
    r = creature_radius(creature);
    if (r < 28.0)
        r = 28.0;
    id = creature_id(creature);
    hit.x = hit.y = hit.z = 0.0;
    if (!g_checkcol((void *)(uintptr_t)VA_WORLDPLANE, a, b, r, &hit, id, 0))
        return 0;
    if (dist2xy(&hit, b) <= 8.0 * 8.0) {
        dz = hit.z - b->z;
        if (dz < 0.0)
            dz = -dz;
        if (dz <= 16.0)
            return 0;
        return 1;
    }
    return 1;
}

/* Bow/skill mesh line (FUN_006e18dc with WorldCollision): radius 0 both
 * ways. SIGHT_Z so dest ground is not the hit. A second shin-height ray
 * catches a platform lip the chest ray skips (Icarus: NeedMove stopped
 * at d≈554 / +144 Z with no further atk FindPath). Hits next to the
 * shooter are the floor underfoot, not a wall. */
static int sight_ray_hit(void *creature, const FVector *a, const FVector *b,
                         double zoff, FVector *hit)
{
    FVector from, to;
    int id;
    if (!g_checkcol || !creature || !a || !b)
        return 0;
    from = *a;
    to = *b;
    from.z += zoff;
    to.z += zoff;
    id = creature_id(creature);
    hit->x = hit->y = hit->z = 0.0;
    return g_checkcol((void *)(uintptr_t)VA_WORLDPLANE, &from, &to, 0.0, hit, id,
                      0)
               ? 1
               : 0;
}

static int sight_hit_is_wall(const FVector *a, const FVector *b, double zoff,
                             const FVector *hit)
{
    double dz, toz;
    if (dist2xy(hit, a) <= 48.0 * 48.0)
        return 0;
    toz = b->z + zoff;
    if (dist2xy(hit, b) <= ARRIVED * ARRIVED) {
        dz = hit->z - toz;
        if (dz < 0.0)
            dz = -dz;
        if (dz <= 24.0)
            return 0;
    }
    return 1;
}

static int sight_blocks(void *creature, const FVector *a, const FVector *b)
{
    FVector hit, hit2;
    if (!g_checkcol || !creature || !a || !b)
        return 0;
    if (sight_ray_hit(creature, a, b, 16.0, &hit) &&
        sight_hit_is_wall(a, b, 16.0, &hit))
        return 1;
    if (sight_ray_hit(creature, a, b, SIGHT_Z, &hit) &&
        sight_hit_is_wall(a, b, SIGHT_Z, &hit))
        return 1;
    if (sight_ray_hit(creature, b, a, SIGHT_Z, &hit2) &&
        sight_hit_is_wall(b, a, SIGHT_Z, &hit2))
        return 1;
    return 0;
}

/* Horizontal rays at the pawn's height. Sloped chest/shin rays to a raised
 * dest fly over a platform lip (Icarus: last atk d≈517 / +120 Z, then
 * NeedMove returned in-range and FindPath stopped). */
static int sight_level_blocks(void *creature, const FVector *a, const FVector *b)
{
    FVector to, hit;
    if (!g_checkcol || !creature || !a || !b)
        return 0;
    to = *b;
    to.z = a->z;
    if (sight_ray_hit(creature, a, &to, 16.0, &hit) &&
        sight_hit_is_wall(a, &to, 16.0, &hit))
        return 1;
    if (sight_ray_hit(creature, a, &to, SIGHT_Z, &hit) &&
        sight_hit_is_wall(a, &to, SIGHT_Z, &hit))
        return 1;
    return 0;
}

static int see_clear(void *geo, void *creature, const FVector *a,
                     const FVector *b, double dest_r)
{
    if (!fat_los(geo, a, b))
        return 0;
    return !world_blocks(creature, a, b, dest_r);
}

static int shot_clear(void *geo, void *creature, const FVector *a,
                      const FVector *b)
{
    (void)geo;
    if (sight_blocks(creature, a, b))
        return 0;
    if (sight_level_blocks(creature, a, b))
        return 0;
    return 1;
}

/* String-pull along an already-offset A* polyline. Fat LOS on top of
 * WallClearance puts one side-ray in the wall. Mesh world_blocks on
 * slopes also fails every cell (ground hit), which made stick crawl
 * 16u hops. Geo center ray only — the polyline already wrapped. */
static int hop_clear(void *geo, void *creature, const FVector *a,
                     const FVector *b, double dest_r)
{
    (void)creature;
    (void)dest_r;
    return los(geo, a, b, NULL);
}

static int hop_progress(const FVector *start, const FVector *dest,
                        const FVector *hop)
{
    double ds, dh;
    if (!start || !dest || !hop)
        return 0;
    ds = sqrt(dist2xy(start, dest));
    dh = sqrt(dist2xy(hop, dest));
    return dh + 8.0 < ds;
}

/* String-pull / stick hop must be a walk, not a warp. Thin geo LOS can
 * chord off a cliff or to the other side of a U-turn in a budget-hit
 * polyline; the pawn then shuttles or drops 1k Z. */
static int hop_sane(const FVector *start, const FVector *dest,
                    const FVector *hop)
{
    double ds, dh, hz, dz;
    if (!start || !dest || !hop)
        return 0;
    dz = hop->z - start->z;
    hz = sqrt(dist2xy(start, hop));
    if (hz > HOP_MAX)
        return 0;
    if (hz < 8.0)
        hz = 8.0;
    if (dz > hz * HOP_GRADE + 8.0 || -dz > hz * HOP_GRADE + 8.0)
        return 0;
    if (dz > (double)UP_STEP + 16.0 || dz < -(double)DOWN_STEP)
        return 0;
    ds = sqrt(dist2xy(start, dest));
    dh = sqrt(dist2xy(hop, dest));
    if (dh > ds + HOP_DETOUR)
        return 0;
    return 1;
}

/* Furthest hop from start along the stored polyline.
 * Never dest — that chord is the clip. Need at least one intermediate.
 * Stop at the first geo/mesh miss: a later vertex after a fail would
 * cut the corner. */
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
            hop_clear(geo, creature, &path[0], &path[best], 16.0) &&
            hop_sane(&path[0], &path[n - 1], &path[best]) &&
            !mesh_clips(creature, &path[0], &path[best]))
            break;
        best++;
    }
    if (best >= n - 1)
        return 0;
    for (i = best + 1; i < n - 1; i++) {
        if (!hop_clear(geo, creature, &path[0], &path[i], 16.0))
            break;
        if (!hop_sane(&path[0], &path[n - 1], &path[i]))
            break;
        if (mesh_clips(creature, &path[0], &path[i]))
            break;
        best = i;
    }
    *out = path[best];
    /* Last stretch: dest is closer than a bounce hop. Thin geo only;
     * fat-LOS already failed for this FindPath. */
    if (dist2xy(&path[0], &path[n - 1]) <= CLOSE_DIST * CLOSE_DIST &&
        hop_clear(geo, creature, &path[0], &path[n - 1], 16.0) &&
        hop_progress(&path[0], &path[n - 1], &path[n - 1]) &&
        !mesh_clips(creature, &path[0], &path[n - 1]))
        *out = path[n - 1];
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
    QueryPerformanceFrequency(&g_qpfreq);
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
    GetPrivateProfileStringW(L"GdPathfind", L"GeoPathFindNpc", L"false", val, 32,
                             ini);
    g_npc_geo = ini_true(val);
    g_budget = (int)GetPrivateProfileIntW(L"GdPathfind", L"PathFindBudget", 15000, ini);
    if (g_budget < 64)
        g_budget = 64;
    if (g_budget > MAX_NODES - 2)
        g_budget = MAX_NODES - 2;
    g_npc_budget = (int)GetPrivateProfileIntW(L"GdPathfind", L"PathFindBudgetNpc",
                                              2000, ini);
    if (g_npc_budget < 64)
        g_npc_budget = 64;
    if (g_npc_budget > MAX_NODES - 2)
        g_npc_budget = MAX_NODES - 2;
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
        if (mesh_clips(creature, start, &to))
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
        st->block_until = 0;
    }
    LeaveCriticalSection(&g_stick_cs);
}

static void stick_copy_path(Stick *st, Scratch *s, const FVector *dest,
                            const FVector *hop)
{
    int n, i, best, out;
    double b2, d2;
    st->path_n = 0;
    st->idx = 1;
    if (!s || s->path_n < 3 || dist2xy(&s->path[s->path_n - 1], dest) > DEST_MATCH)
        return;
    n = s->path_n;
    best = 1;
    b2 = 1.0e300;
    for (i = 1; i < n - 1; i++) {
        d2 = dist2xy(&s->path[i], hop);
        if (d2 < b2) {
            b2 = d2;
            best = i;
        }
    }
    /* Keep the unused tail from the hop, not the prefix already behind
     * the pawn. Truncating from path[0] left [last-cell, dest] on long
     * wall routes and forced a full re-A* every ~2k units. */
    if (best < 1)
        best = 1;
    out = 0;
    st->path[out++] = (best > 1) ? s->path[best - 1] : s->path[0];
    for (i = best; i < n - 1 && out < STICK_PATH - 1; i++)
        st->path[out++] = s->path[i];
    if (out < STICK_PATH)
        st->path[out++] = s->path[n - 1];
    st->path_n = out;
    st->idx = (out > 2) ? 1 : 0;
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

/* ret=2 (and 0) make CMoveAction / CMoveToTargetAction walk dest.
 * 16:05 stuck ret=2 still moved 500u into the mountain. Steer to here. */
static int hold_here(const FVector *start, FVector *out)
{
    if (!start || !out)
        return 0;
    *out = *start;
    return 1;
}

static void stick_block(void *creature, const FVector *dest)
{
    Stick *st;
    if (!creature || !dest || !g_stick_init)
        return;
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    st->creature = creature;
    st->dest = *dest;
    st->valid = 0;
    st->path_n = 0;
    st->block_until = GetTickCount() + FAIL_MS;
    LeaveCriticalSection(&g_stick_cs);
}

static int stick_blocked(void *creature, const FVector *dest)
{
    Stick *st;
    DWORD now, left;
    int yes = 0;
    if (!creature || !dest || !g_stick_init)
        return 0;
    now = GetTickCount();
    EnterCriticalSection(&g_stick_cs);
    st = &g_stick[stick_slot(creature)];
    if (st->creature == creature && st->block_until &&
        dist2xy(&st->dest, dest) <= DEST_MATCH) {
        left = st->block_until - now;
        if (left && left < (DWORD)FAIL_MS + 2000u)
            yes = 1;
    }
    LeaveCriticalSection(&g_stick_cs);
    return yes;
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
        hop_committed(creature, start, dest, out) &&
        hop_sane(start, dest, out) &&
        !mesh_clips(creature, start, out))
        return 1;
    if (!stick_commit(creature, dest, &side, &origin) || !side || n < 3)
        return 0;
    for (i = 1; i < n - 1; i++) {
        if (dist2xy(start, &path[i]) < MIN_HOP * MIN_HOP)
            continue;
        hs = hop_side(&origin, dest, &path[i]);
        if (hs && hs != side)
            continue;
        if (!hop_clear(geo, creature, start, &path[i], 16.0))
            continue;
        if (!hop_sane(start, dest, &path[i]))
            continue;
        if (mesh_clips(creature, start, &path[i]))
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
        if (mesh_clips(creature, start, &local.hop)) {
            stick_drop_path(creature);
            return 0;
        }
        if (!hop_sane(start, dest, &local.hop)) {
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
            hop_committed(creature, start, dest, out) &&
            hop_sane(start, dest, out) &&
            !mesh_clips(creature, start, out)) {
            stick_update_hop(creature, start, out, best, 1.0e9);
            return 1;
        }
        /* String-pull failed (corner). Keep the next polyline vertex
         * instead of dropping the path and re-running A*. */
        if (hop_clear(geo, creature, start, &local.path[best], 16.0) &&
            hop_committed(creature, start, dest, &local.path[best]) &&
            hop_sane(start, dest, &local.path[best]) &&
            !mesh_clips(creature, start, &local.path[best])) {
            *out = local.path[best];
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
 * through a wall or a slope. Keep moving until geo corridor AND the
 * chest-height mesh shot to the target are both clear. */
static unsigned char FASTCALL Hook_NeedMove(void *creature, void *target,
                                            double range)
{
    unsigned char need;
    void *geo, **vt, *share;
    FVector a, b, tmp;
    GetPos_fn getpos;

    if (!g_orig_need)
        return 1;
    if (!creature_is_user(creature) && !g_npc_geo)
        return g_orig_need(creature, target, range);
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
    /* Landscape slopes are not in CheckCollision. Mesh rays said clear at
     * d≈508 / +128 Z (Icarus) while bow LOS was still blocked. Keep closing
     * until the pawn is near the same height or on top of the target. */
    if (b.z - a.z > 24.0 && dist2xy(&a, &b) > ARRIVED * ARRIVED)
        return 1;
    if (shot_clear(geo, creature, &a, &b))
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
    int n, timed, ret, expn, pathn, action, pf_budget, reached;
    double hx, hy, d2;
    const wchar_t *kind;
    long astar_us;
    LARGE_INTEGER t0, t1, a0, a1;
    uintptr_t ra;

    timed = g_log;
    ret = 2;
    expn = 0;
    pathn = 0;
    action = 0;
    astar_us = 0;
    kind = L"?";
    ra = PF_RETURN_ADDR();
    if (g_image && ra >= g_image) {
        unsigned rva = (unsigned)(ra - g_image);
        if ((rva >= RVA_TARGETACTION_LO && rva < RVA_TARGETACTION_HI) ||
            (rva >= RVA_TARGET_VEHICLE_LO && rva < RVA_TARGET_VEHICLE_HI))
            action = 1;
    }
    if (timed)
        QueryPerformanceCounter(&t0);

    if (!g_orig) {
        kind = L"none";
        ret = 2;
        goto done;
    }
    if (!creature_is_user(creature) && !g_npc_geo)
        return g_orig(world, start, dest, out, budget, creature);
    if (!geo_enabled_for(ra)) {
        kind = L"stock";
        ret = g_orig(world, start, dest, out, budget, creature);
        goto done;
    }
    geo = geo_ptr();
    if (!geo || !start || !dest || !out) {
        kind = L"stock";
        ret = g_orig(world, start, dest, out, budget, creature);
        goto done;
    }
    {
        if (action) {
            /* Raised dest: sloped shot rays clear over a lip while bow LOS
             * does not. Never beeline; A* the ramp. */
            if (dest->z - start->z <= 24.0 &&
                shot_clear(geo, creature, start, dest)) {
                stick_clear(creature);
                if (!los(geo, start, dest, &last)) {
                    kind = L"stock";
                    ret = g_orig(world, start, dest, out, budget, creature);
                    goto done;
                }
                *out = last;
                kind = L"straight";
                ret = 0;
                goto done;
            }
        } else if (see_clear(geo, creature, start, dest, 16.0)) {
            stick_clear(creature);
            if (!los(geo, start, dest, &last)) {
                kind = L"stock";
                ret = g_orig(world, start, dest, out, budget, creature);
                goto done;
            }
            *out = last;
            kind = L"straight";
            ret = 0;
            goto done;
        }
    }
    if (stick_blocked(creature, dest)) {
        hold_here(start, out);
        kind = L"stuck";
        ret = 1;
        goto done;
    }
    /* Click on a wall edge (dest closer to a wall than WallClearance) and
     * already in that last stretch: walk dest, do not wrap/weave. A dest
     * through a wall still wraps — last will not reach dest. */
    if (g_clearance > 0 &&
        dist2xy(start, dest) <= (double)g_clearance * (double)g_clearance &&
        wall_within_clearance(geo, dest)) {
        last = *start;
        if (move3(geo, start, dest, MAX_STRAIGHT, &last) &&
            dist2xy(&last, dest) <= ARRIVED * ARRIVED &&
            !mesh_clips(creature, start, &last)) {
            stick_clear(creature);
            *out = last;
            kind = L"edge";
            ret = 0;
            goto done;
        }
    }
    /* Fat corridor fails in a doorway / next to a wall for the last few
     * cells. Full A* then burns the budget and hops bounce (hd > d). */
    if (dist2xy(start, dest) <= CLOSE_DIST * CLOSE_DIST) {
        last = *start;
        if (los(geo, start, dest, &last) &&
            dist2xy(&last, dest) <= ARRIVED * ARRIVED &&
            !mesh_clips(creature, start, dest)) {
            stick_clear(creature);
            *out = last;
            kind = L"close";
            ret = 0;
            goto done;
        }
        last = *start;
        if (move3(geo, start, dest, CLOSE_DIST + 16.0, &last) &&
            dist2xy(start, &last) >= MIN_HOP * MIN_HOP &&
            hop_sane(start, dest, &last) &&
            !mesh_clips(creature, start, &last)) {
            stick_clear(creature);
            *out = last;
            if (dist2xy(&last, dest) <= ARRIVED * ARRIVED) {
                kind = L"close";
                ret = 0;
            } else {
                kind = L"close";
                ret = 1;
            }
            goto done;
        }
        if (greedy_step(geo, start, dest, out, 0.0, 0.0, creature) &&
            hop_progress(start, dest, out) &&
            hop_sane(start, dest, out) &&
            !mesh_clips(creature, start, out)) {
            stick_clear(creature);
            kind = L"close";
            ret = 1;
            goto done;
        }
        /* Attack dest still above us (Icarus slope): do not fail-hold inside
         * CLOSE_DIST — that stopped routing at d≈508 while LOS was still
         * blocked by landscape the mesh does not contain. */
        if (!(action && dest->z - start->z > 24.0)) {
            stick_clear(creature);
            hold_here(start, out);
            kind = L"fail";
            ret = 1;
            goto done;
        }
    }
    if (stick_follow(geo, creature, start, dest, out) &&
        hop_committed(creature, start, dest, out)) {
        kind = L"stick";
        ret = 1;
        goto done;
    }
    s = scratch_get();
    if (s && continue_path(geo, s, start, dest, creature, out) &&
        hop_committed(creature, start, dest, out)) {
        pathn = s->path_n;
        stick_save(creature, start, dest, out, s);
        kind = L"continue";
        ret = 1;
        goto done;
    }
    d2 = dist2xy(start, dest);
    /* Geo A* is local. 17:22 5km clicks ran 150–278ms A* then FAIL_MS hold. */
    if (d2 > GEO_RANGE * GEO_RANGE) {
        n = g_orig(world, start, dest, out, budget, creature);
        if (n == 1 && dist2xy(start, out) >= MIN_HOP * MIN_HOP) {
            stick_save(creature, start, dest, out, NULL);
            kind = L"pathnode";
            ret = 1;
            goto done;
        }
        kind = L"stock";
        ret = n;
        goto done;
    }
    hx = 0.0;
    hy = 0.0;
    stick_heading(creature, dest, &hx, &hy);
    pf_budget = creature_is_user(creature) ? g_budget : g_npc_budget;
    if (d2 <= 192.0 * 192.0 && pf_budget > LOCAL_ASTAR)
        pf_budget = LOCAL_ASTAR;
    if (timed)
        QueryPerformanceCounter(&a0);
    n = astar(geo, start, dest, pf_budget, hx, hy, creature);
    if (timed) {
        QueryPerformanceCounter(&a1);
        astar_us = qpc_us(&a0, &a1);
    }
    s = scratch_get();
    if (s) {
        expn = s->n;
        pathn = s->path_n;
    }
    /* DEST_MATCH 48 treated a 17u leftover as arrived on a budget-miss path. */
    reached = (s && s->path_n >= 2 &&
               dist2xy(&s->path[s->path_n - 1], dest) <= ARRIVED * ARRIVED);
    if (n >= 2 && s && reached &&
        pick_hop(geo, s->path, s->path_n, out, creature, start, dest)) {
        stick_save(creature, start, dest, out, s);
        kind = L"routed";
        ret = 1;
        goto done;
    }
    /* Pathnode once. No greedy 16u step — that re-triggers A* forever. */
    n = g_orig(world, start, dest, out, budget, creature);
    if (n == 1 && dist2xy(start, out) >= MIN_HOP * MIN_HOP &&
        hop_committed(creature, start, dest, out)) {
        stick_save(creature, start, dest, out, NULL);
        kind = L"pathnode";
        ret = 1;
        goto done;
    }
    stick_block(creature, dest);
    hold_here(start, out);
    kind = L"stuck";
    ret = 1;
done:
    if (timed) {
        long tot;
        QueryPerformanceCounter(&t1);
        tot = qpc_us(&t0, &t1);
        pf_note(creature, kind, ret, tot, astar_us, expn, pathn, action,
                start, dest, (ret == 2) ? NULL : out);
    }
    return ret;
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
    QueryPerformanceFrequency(&g_qpfreq);
    g_ms = (MoveStraight3_fn)(base + RVA_MOVESTRAIGHT3);
    g_getmgr = (GetMgr_fn)(base + RVA_GETMGR);
    g_checkcol = (CheckCollision_fn)(base + RVA_CHECKCOLLISION);
    g_clog_add = (CLogAdd_fn)(base + RVA_CLOG_ADD);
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
    g_clog_add = (CLogAdd_fn)((uintptr_t)GetModuleHandleW(NULL) + RVA_CLOG_ADD);
    if (!host_ok() || !hash_ok()) {
        clog_print(L"GdPathfind: host or hash mismatch, idle");
        return 0;
    }
    if (!g_click && !g_action) {
        clog_print(L"GdPathfind: GeoPathFind and GeoPathFindAction off, idle");
        return 0;
    }
    if (install_hook()) {
        InterlockedExchange(&g_ready, 1);
        if (g_log)
            clog_print(L"GdPathfind: hook installed");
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
