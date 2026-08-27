# GdPathfind

Geo A* is very expensive and should not be used.
This is a proof of concept, not suitable for a Public Server.
Use it to learn on how to hook functions without modifying the original binary.

In-process geo pathfinding for Glory Days `L2Server.exe`. It does **not**
replace or unload `pathnode.bin`.

`pathnode.bin` still loads at world start. GdPathfind hooks
`CPathNodeWorld::FindPath` and, when the matching ini flag is on, tries
geodata first. Pathnode is the fallback, not the primary router.

## Extenders

L2Server already imports `VERSION.dll`. **Extenders** is a small proxy built
as `version.dll` that sits next to the exe. It forwards VERSION APIs through
`kernelbase.dll` (already loaded under a different basename) and
`LoadLibrary`s every `extenders\*.ext` in name order. The exe is not patched.

Any other binary in the same folder that imports `VERSION.dll` also loads
Extenders and the `.ext` files. Each plugin decides whether to hook. GdPathfind
requires host `L2Server.exe` and a matching SHA-256 of that exe (`Host` /
`HostSha256`). Wrong process or binary = loaded, idle, no patches.

```
l2server\
  L2Server.exe          # unpatched
  version.dll           # Extenders (must keep this filename)
  extenders\
    GdPathfind.ext
    GdPathfind.ini
```

Copy `version.dll` next to `L2Server.exe` and both extender files into
`extenders\`. Stock pathfind flags stay in `L2Server.ini`
(`UserPathFind`, `WorldCollision`). GdPathfind's own keys are only in
`extenders\GdPathfind.ini`.

Uninstall: delete `version.dll` and `extenders\`.

## Click vs talk/attack

`FindPath` is shared. Which geo flag applies depends on who called it:

| Setting | Used for |
| --- | --- |
| `GeoPathFind` | Normal click movement (`CMoveAction`) |
| `GeoPathFindAction` | NPC double-click, talk, and attack (`CMoveToTargetAction`) |

The two flags are independent. Click-only: `GeoPathFind=true` and
`GeoPathFindAction=false`. Attack-only: the reverse. Both false: the
extender stays idle (no hooks).

Stock talk/attack skipped FindPath for players (`IsUser`) and sent
`MoveToPawn` — the client interpolates a straight line at the NPC and
sticks on any wall. `GeoPathFindAction=true` puts players on the NPC
FindPath branch (`MoveToLocation` hops). In-range users still
`MoveToPawn` when geo **and** world mesh to the target are clear.

That branch only steers if FindPath returns **1**. Return 0 or 2 both walk
straight at the target.

## How a geo `FindPath` runs

1. **Fat-straight geo** (`MoveStraight3` plus a pawn-width corridor) — if
   the line is open **and** world mesh does not block it, return 0 (walk
   dest, no hops).
2. **Cell A\*** on geodata (8-connected NSWE via `MoveStraight3`, budget
   from `PathFindBudget`) — first pawn-width waypoint at a corner, return 1.
3. **Pathnode A\*** — if geo A\* fails (budget, gap, no path), call the
   original `FindPath` on `pathnode.bin`.

Hops exist only where a chord would clip. A fat-clear corridor is one move.

Skill/attack LOS is `CWorldPlaneCollision::CheckCollision` (mesh), not geo.
Geo can chord through a building or a slope the mesh still blocks. With
`GeoPathFindAction`, NeedMove and target FindPath use a chest-height thin
mesh ray (same two-way radius-0 test as `WorldCollision` skills). A slope
hit in front of the NPC is a block, not “reached the body.” Click movement
still uses a feet/pawn-width walk test. NeedMove does not stop and FindPath
does not return 0 until that shot line is clear.

## Lookahead

Applies only when `GeoPathFind=true` (click `CMoveAction`).

Stock `SetMoving` calls FindPath when remaining XY distance to the current
waypoint is ≤ 1. The pawn finishes the hop, velocity hits zero, then the
next dest goes out.

This extender:

1. Repaths when remaining distance is ~**150ms of this pawn's speed**.
2. Shortens the next `CalcMidDest` timer so SetMoving runs ~150ms before
   the waypoint. Long stretches still tick every 800ms.

Player ping is not stored on `User`. 150ms is a fixed lead that covers
typical RTT without firing a full tick early.

## `extenders/GdPathfind.ini`

Section `[GdPathfind]`. Booleans accept `true`, `1`, or `yes`
(case-insensitive). Anything else is false.

| Key | Default | Meaning |
| --- | --- | --- |
| `Host` | `L2Server.exe` | Host exe basename (case-insensitive). Wrong name = idle. |
| `HostSha256` | *(required)* | SHA-256 of that exe, 64 hex digits. Spaces and dashes ignored. Wrong hash = idle. Update after replacing `L2Server.exe`. |
| `GeoPathFind` | `true` | Geo routing for **player click / CMoveAction**. |
| `GeoPathFindNpc` | `false` | Geo routing for NPC SuperPoint / walk-to-point and NPC attack. `false` = stock pathnode (recommended: NPC ticks at `PathFindBudget` stall the world thread). |
| `GeoPathFindAction` | `true` | Geo routing for **player double-click, talk, and attack** (`CMoveToTargetAction`). |
| `PathFindBudget` | `15000` | Geo-cell A\* expansions per FindPath (not world units, not pathnode pops). Clamped to 64–16382. Raise for longer geo routes; if A\* still cannot finish, that call uses pathnode. |
| `PathFindBudgetNpc` | `2000` | NPC / non-user A\* cap. Users keep `PathFindBudget`. |
| `WallClearance` | `24` | World units hops are pushed off blocked neighbors. Stops the client scraping a wall and warping to the dest. `0` = cell centers. Clamped to 0–64. Raise if you still clip; lower if tight doorways get skipped. The **last hop is not offset** when the click dest is already within this many units of a wall. |
| `GeoPathFindLog` | `0` | `0` = quiet. Non-zero = `CLog::Add` (L2Server console and L2LogD `log\system\*-server-system*.log`). Slow FindPath (≥2ms total or ≥1ms A\*) logs immediately with `from` / `dest` / `hop`. Every user hop that is not fat-straight also logs (`kind`, `click`/`atk`, creature `id`, path length, XY `d` and hop `hd`). A summary (avg/max, user vs npc counts) every 50 calls or 5s. Fast NPC ticks are not detailed. |

Stock keys that are **not** in this file:

```ini
; L2Server.ini [Setting]
UserPathFind=true
WorldCollision=true
```

## Build

Zig (used in this repo), **x64** only:

```
zig cc -shared -O2 -target x86_64-windows-gnu -o GdPathfind.ext gdpathfind.c -lkernel32 -lbcrypt
zig cc -shared -Os -s -target x86_64-windows-gnu -o version.dll extenders.c version.def -lkernel32
```

`-o GdPathfind.ext` is enough — `-shared` already emits a DLL PE; the
extension is just the filename Extenders loads (`extenders\*.ext`). Copy
that file into `extenders\` on the world. Extenders itself must stay
`version.dll`.

Visual Studio x64:

```
cl /nologo /O2 /LD /Fe:GdPathfind.ext gdpathfind.c /link /DLL kernel32.lib bcrypt.lib
cl /nologo /O2 /LD /Fe:version.dll extenders.c /def:version.def /link /DLL kernel32.lib
```

`version.def` keeps the PE export name `version` — Extenders must ship as
`version.dll`.
