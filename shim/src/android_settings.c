/* Android run-time settings, backed by igi.cfg (see shim/include/android_settings.h).
 *
 * The file lives in the app's external storage, next to the pc/ directory
 * (the same place the Vita keeps it: ux0:data/igi/igi.cfg next to
 * ux0:data/igi/pc). One key=value per line, '#' comments, blank lines
 * ignored. The game reads it at start-up; there is no in-game editor for it
 * in Phase 1 (the Vita menu pattern covers that in Phase 2). */
#if defined(__ANDROID__)
#include "android_settings.h"

#include "runtime.h"

#include <SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char s_storage[1024];
static int s_storage_ok;

const char *android_storage_path(void)
{
    if (s_storage_ok)
        return s_storage;

    /* The folder picked on launch is copied to pc/ in the app's external
     * files directory; that copy wins over the legacy fixed locations. */
    const char *ext = SDL_AndroidGetExternalStoragePath();
    if (ext && *ext) {
        char test_path[1100];
        snprintf(test_path, sizeof(test_path), "%s/pc/IGI.exe", ext);
        FILE *f = fopen(test_path, "rb");
        if (f) {
            fclose(f);
            snprintf(s_storage, sizeof(s_storage), "%s", ext);
            s_storage_ok = 1;
            rt_log("android: game data at %s/pc", s_storage);
            return s_storage;
        }
    }

    static const char *candidates[] = {
        "/sdcard/ProjectIGI",
        "/sdcard/igi",
        "/storage/emulated/0/ProjectIGI",
        "/storage/emulated/0/igi",
        "/sdcard/Download/ProjectIGI",
        "/sdcard/Download/igi",
        "/storage/emulated/0/Download/ProjectIGI",
        "/storage/emulated/0/Download/igi",
        NULL
    };

    for (int i = 0; candidates[i]; i++) {
        char test_path[1100];
        snprintf(test_path, sizeof(test_path), "%s/pc/IGI.exe", candidates[i]);
        FILE *f = fopen(test_path, "rb");
        if (f) {
            fclose(f);
            snprintf(s_storage, sizeof(s_storage), "%s", candidates[i]);
            s_storage_ok = 1;
            rt_log("android: found game data at %s", s_storage);
            return s_storage;
        }
    }

    if (!ext || !*ext)
        return NULL;
    snprintf(s_storage, sizeof(s_storage), "%s", ext);
    s_storage_ok = 1;
    return s_storage;
}

static char s_controls_path[1024 + 32];
static int s_controls_path_ok;

const char *android_controls_path(void)
{
    const char *root = android_storage_path();
    if (!root)
        return NULL;
    if (!s_controls_path_ok) {
        snprintf(s_controls_path, sizeof(s_controls_path), "%s/touch_layout.json", root);
        s_controls_path_ok = 1;
    }
    return s_controls_path;
}

static char s_cfg[8192];
static int s_loaded;

void android_settings_init(void)
{
    if (s_loaded)
        return;
    s_loaded = 1;
    const char *root = android_storage_path();
    if (!root)
        return;
    char path[1100];
    snprintf(path, sizeof(path), "%s/igi.cfg", root);
    FILE *f = fopen(path, "r");
    if (!f) {
        rt_log("android: no igi.cfg at %s (defaults apply)", path);
        return;
    }
    size_t n = fread(s_cfg, 1, sizeof(s_cfg) - 1, f);
    s_cfg[n] = 0;
    fclose(f);
    rt_log("android: read igi.cfg (%u bytes)", (unsigned)n);
}

/* Value of `key` in the loaded file (the text after "key=" up to the end of
 * the line, with trailing whitespace stripped), or NULL. */
const char *android_cfg_get(const char *key)
{
    if (!s_loaded)
        android_settings_init();
    size_t kn = strlen(key);
    for (const char *p = s_cfg; *p;) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        /* Skip leading whitespace and '#' comments. */
        size_t i = 0;
        while (i < len && (p[i] == ' ' || p[i] == '\t' || p[i] == '\r'))
            i++;
        if (i < len && p[i] != '#' && len - i > kn && memcmp(p + i, key, kn) == 0 && p[i + kn] == '=') {
            static char val[256];
            size_t vn = len - i - kn - 1;
            if (vn >= sizeof(val))
                vn = sizeof(val) - 1;
            memcpy(val, p + i + kn + 1, vn);
            val[vn] = 0;
            /* Strip trailing whitespace. */
            while (vn > 0 && (val[vn - 1] == ' ' || val[vn - 1] == '\t' || val[vn - 1] == '\r'))
                val[--vn] = 0;
            return val;
        }
        p = eol ? eol + 1 : p + len;
    }
    return NULL;
}

int android_settings_aspect_keep(void)
{
    /* Widescreen is the default: the guest runs a wide mode matching the
     * phone screen (ddraw.c wide_mode_width), filling it with correct
     * proportions. Only an explicit aspect=keep in igi.cfg restores the
     * retail 4:3 mode pillarboxed (black bars). */
    const char *v = android_cfg_get("aspect");
    return v && strcmp(v, "keep") == 0;
}

#endif
