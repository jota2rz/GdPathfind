/*
 * Extenders - VERSION.dll proxy. L2Server (and any other exe in this folder
 * that imports VERSION.dll) loads this file as version.dll.
 *
 * Version APIs are forwarded through kernelbase.dll (already in-process,
 * different basename). Then every extenders\*.ext is LoadLibrary'd in name
 * order. Each plugin decides whether the host process is one it should hook.
 */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <string.h>

#define MAX_EXT 64

static BOOL (WINAPI *pGetFileVersionInfoA)(LPCSTR, DWORD, DWORD, LPVOID);
static BOOL (WINAPI *pGetFileVersionInfoByHandle)(DWORD, HANDLE, LPVOID, DWORD);
static BOOL (WINAPI *pGetFileVersionInfoExA)(DWORD, LPCSTR, DWORD, DWORD, LPVOID);
static BOOL (WINAPI *pGetFileVersionInfoExW)(DWORD, LPCWSTR, DWORD, DWORD, LPVOID);
static DWORD (WINAPI *pGetFileVersionInfoSizeA)(LPCSTR, LPDWORD);
static DWORD (WINAPI *pGetFileVersionInfoSizeExA)(DWORD, LPCSTR, LPDWORD);
static DWORD (WINAPI *pGetFileVersionInfoSizeExW)(DWORD, LPCWSTR, LPDWORD);
static DWORD (WINAPI *pGetFileVersionInfoSizeW)(LPCWSTR, LPDWORD);
static BOOL (WINAPI *pGetFileVersionInfoW)(LPCWSTR, DWORD, DWORD, LPVOID);
static DWORD (WINAPI *pVerFindFileA)(DWORD, LPSTR, LPSTR, LPSTR, LPSTR, PUINT, LPSTR, PUINT);
static DWORD (WINAPI *pVerFindFileW)(DWORD, LPWSTR, LPWSTR, LPWSTR, LPWSTR, PUINT, LPWSTR, PUINT);
static DWORD (WINAPI *pVerInstallFileA)(DWORD, LPSTR, LPSTR, LPSTR, LPSTR, LPSTR, LPSTR, PUINT);
static DWORD (WINAPI *pVerInstallFileW)(DWORD, LPWSTR, LPWSTR, LPWSTR, LPWSTR, LPWSTR, LPWSTR, PUINT);
static DWORD (WINAPI *pVerLanguageNameA)(DWORD, LPSTR, DWORD);
static DWORD (WINAPI *pVerLanguageNameW)(DWORD, LPWSTR, DWORD);
static BOOL (WINAPI *pVerQueryValueA)(LPCVOID, LPCSTR, LPVOID *, PUINT);
static BOOL (WINAPI *pVerQueryValueW)(LPCVOID, LPCWSTR, LPVOID *, PUINT);

BOOL WINAPI GetFileVersionInfoA(LPCSTR a, DWORD b, DWORD c, LPVOID d)
{
    return pGetFileVersionInfoA ? pGetFileVersionInfoA(a, b, c, d) : FALSE;
}

BOOL WINAPI GetFileVersionInfoByHandle(DWORD a, HANDLE b, LPVOID c, DWORD d)
{
    return pGetFileVersionInfoByHandle ? pGetFileVersionInfoByHandle(a, b, c, d) : FALSE;
}

BOOL WINAPI GetFileVersionInfoExA(DWORD a, LPCSTR b, DWORD c, DWORD d, LPVOID e)
{
    return pGetFileVersionInfoExA ? pGetFileVersionInfoExA(a, b, c, d, e) : FALSE;
}

BOOL WINAPI GetFileVersionInfoExW(DWORD a, LPCWSTR b, DWORD c, DWORD d, LPVOID e)
{
    return pGetFileVersionInfoExW ? pGetFileVersionInfoExW(a, b, c, d, e) : FALSE;
}

DWORD WINAPI GetFileVersionInfoSizeA(LPCSTR a, LPDWORD b)
{
    return pGetFileVersionInfoSizeA ? pGetFileVersionInfoSizeA(a, b) : 0;
}

DWORD WINAPI GetFileVersionInfoSizeExA(DWORD a, LPCSTR b, LPDWORD c)
{
    return pGetFileVersionInfoSizeExA ? pGetFileVersionInfoSizeExA(a, b, c) : 0;
}

DWORD WINAPI GetFileVersionInfoSizeExW(DWORD a, LPCWSTR b, LPDWORD c)
{
    return pGetFileVersionInfoSizeExW ? pGetFileVersionInfoSizeExW(a, b, c) : 0;
}

DWORD WINAPI GetFileVersionInfoSizeW(LPCWSTR a, LPDWORD b)
{
    return pGetFileVersionInfoSizeW ? pGetFileVersionInfoSizeW(a, b) : 0;
}

BOOL WINAPI GetFileVersionInfoW(LPCWSTR a, DWORD b, DWORD c, LPVOID d)
{
    return pGetFileVersionInfoW ? pGetFileVersionInfoW(a, b, c, d) : FALSE;
}

DWORD WINAPI VerFindFileA(DWORD a, LPSTR b, LPSTR c, LPSTR d, LPSTR e, PUINT f, LPSTR g, PUINT h)
{
    return pVerFindFileA ? pVerFindFileA(a, b, c, d, e, f, g, h) : 0;
}

DWORD WINAPI VerFindFileW(DWORD a, LPWSTR b, LPWSTR c, LPWSTR d, LPWSTR e, PUINT f, LPWSTR g, PUINT h)
{
    return pVerFindFileW ? pVerFindFileW(a, b, c, d, e, f, g, h) : 0;
}

DWORD WINAPI VerInstallFileA(DWORD a, LPSTR b, LPSTR c, LPSTR d, LPSTR e, LPSTR f, LPSTR g, PUINT h)
{
    return pVerInstallFileA ? pVerInstallFileA(a, b, c, d, e, f, g, h) : 0;
}

DWORD WINAPI VerInstallFileW(DWORD a, LPWSTR b, LPWSTR c, LPWSTR d, LPWSTR e, LPWSTR f, LPWSTR g, PUINT h)
{
    return pVerInstallFileW ? pVerInstallFileW(a, b, c, d, e, f, g, h) : 0;
}

DWORD WINAPI VerLanguageNameA(DWORD a, LPSTR b, DWORD c)
{
    return pVerLanguageNameA ? pVerLanguageNameA(a, b, c) : 0;
}

DWORD WINAPI VerLanguageNameW(DWORD a, LPWSTR b, DWORD c)
{
    return pVerLanguageNameW ? pVerLanguageNameW(a, b, c) : 0;
}

BOOL WINAPI VerQueryValueA(LPCVOID a, LPCSTR b, LPVOID *c, PUINT d)
{
    return pVerQueryValueA ? pVerQueryValueA(a, b, c, d) : FALSE;
}

BOOL WINAPI VerQueryValueW(LPCVOID a, LPCWSTR b, LPVOID *c, PUINT d)
{
    return pVerQueryValueW ? pVerQueryValueW(a, b, c, d) : FALSE;
}

static void dirname_of(wchar_t *path)
{
    wchar_t *slash = path;
    wchar_t *p;
    for (p = path; *p; p++) {
        if (*p == L'\\' || *p == L'/')
            slash = p;
    }
    slash[1] = 0;
}

static int wcat(wchar_t *dst, size_t cap, const wchar_t *add)
{
    size_t n = 0, m = 0;
    while (dst[n])
        n++;
    while (add[m])
        m++;
    if (n + m + 1 > cap)
        return 0;
    while (*add)
        dst[n++] = *add++;
    dst[n] = 0;
    return 1;
}

static FARPROC from(HMODULE a, HMODULE b, const char *name)
{
    FARPROC p = a ? GetProcAddress(a, name) : NULL;
    if (!p && b)
        p = GetProcAddress(b, name);
    return p;
}

/* Resolve through kernelbase (already loaded, different basename). A second
 * version.dll cannot be mapped - Windows keys modules by name, which is why
 * a sidecar copy is unnecessary. ASI Loader does the same. */
static int load_real(HINSTANCE self)
{
    HMODULE kb, k32;
    (void)self;
    kb = GetModuleHandleW(L"kernelbase.dll");
    if (!kb)
        kb = LoadLibraryW(L"kernelbase.dll");
    k32 = GetModuleHandleW(L"kernel32.dll");
    if (!kb)
        return 0;

    pGetFileVersionInfoA = (void *)from(kb, k32, "GetFileVersionInfoA");
    pGetFileVersionInfoByHandle = (void *)from(kb, k32, "GetFileVersionInfoByHandle");
    pGetFileVersionInfoExA = (void *)from(kb, k32, "GetFileVersionInfoExA");
    pGetFileVersionInfoExW = (void *)from(kb, k32, "GetFileVersionInfoExW");
    pGetFileVersionInfoSizeA = (void *)from(kb, k32, "GetFileVersionInfoSizeA");
    pGetFileVersionInfoSizeExA = (void *)from(kb, k32, "GetFileVersionInfoSizeExA");
    pGetFileVersionInfoSizeExW = (void *)from(kb, k32, "GetFileVersionInfoSizeExW");
    pGetFileVersionInfoSizeW = (void *)from(kb, k32, "GetFileVersionInfoSizeW");
    pGetFileVersionInfoW = (void *)from(kb, k32, "GetFileVersionInfoW");
    pVerFindFileA = (void *)from(kb, k32, "VerFindFileA");
    pVerFindFileW = (void *)from(kb, k32, "VerFindFileW");
    pVerInstallFileA = (void *)from(kb, k32, "VerInstallFileA");
    pVerInstallFileW = (void *)from(kb, k32, "VerInstallFileW");
    pVerLanguageNameA = (void *)from(kb, k32, "VerLanguageNameA");
    pVerLanguageNameW = (void *)from(kb, k32, "VerLanguageNameW");
    pVerQueryValueA = (void *)from(kb, k32, "VerQueryValueA");
    pVerQueryValueW = (void *)from(kb, k32, "VerQueryValueW");
    return pGetFileVersionInfoW && pGetFileVersionInfoSizeW && pVerQueryValueW;
}

static int wcmp(const wchar_t *a, const wchar_t *b)
{
    for (;;) {
        if (*a != *b)
            return (int)*a - (int)*b;
        if (!*a)
            return 0;
        a++;
        b++;
    }
}

static void load_extenders(HINSTANCE self)
{
    wchar_t dir[MAX_PATH];
    wchar_t glob[MAX_PATH];
    wchar_t names[MAX_EXT][MAX_PATH];
    WIN32_FIND_DATAW fd;
    HANDLE find;
    UINT n;
    int count = 0, i, j;

    n = GetModuleFileNameW(self, dir, MAX_PATH);
    if (n == 0 || n >= MAX_PATH)
        return;
    dirname_of(dir);
    glob[0] = 0;
    if (!wcat(glob, MAX_PATH, dir) || !wcat(glob, MAX_PATH, L"extenders\\*.ext"))
        return;

    find = FindFirstFileW(glob, &fd);
    if (find == INVALID_HANDLE_VALUE)
        return;
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)
            continue;
        if (count >= MAX_EXT)
            break;
        names[count][0] = 0;
        if (wcat(names[count], MAX_PATH, dir) &&
            wcat(names[count], MAX_PATH, L"extenders\\") &&
            wcat(names[count], MAX_PATH, fd.cFileName))
            count++;
    } while (FindNextFileW(find, &fd));
    FindClose(find);

    for (i = 1; i < count; i++) {
        wchar_t tmp[MAX_PATH];
        int k = i;
        memcpy(tmp, names[i], sizeof(tmp));
        while (k > 0 && wcmp(names[k - 1], tmp) > 0) {
            memcpy(names[k], names[k - 1], sizeof(tmp));
            k--;
        }
        memcpy(names[k], tmp, sizeof(tmp));
    }

    for (j = 0; j < count; j++) {
        if (!LoadLibraryW(names[j]))
            OutputDebugStringW(L"Extenders: LoadLibrary failed for an .ext\n");
    }
}

BOOL WINAPI DllMain(HINSTANCE inst, DWORD reason, LPVOID res)
{
    (void)res;
    if (reason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(inst);
        if (!load_real(inst))
            return FALSE;
        load_extenders(inst);
    }
    return TRUE;
}
