/* Case-insensitive host path resolution.
 *
 * The retail data was authored for Windows, where file lookup ignores case:
 * the game asks for e.g. language/ENGLISH/menusystem.res and
 * menusystem/mainmenu.qvm whatever case the copied folder actually uses
 * (Language/English/..., MenuSystem/MainMenu.qvm, ...). Android storage is
 * case-sensitive, so an exact-case miss is retried component by component,
 * matching each directory entry case-insensitively. The user-picked game
 * folder copy is also normalised to lower case on copy
 * (GameFolderActivity); this resolver covers copies made any other way.
 * A path that does not exist at all is left with its existing parent
 * resolved and the missing tail unchanged, so file creation still lands in
 * the right directory. */
#include "runtime.h"

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

int host_path_resolve_case(char *path, size_t size)
{
    if (!path || !*path || access(path, F_OK) == 0)
        return 1;

    char resolved[1200];
    char rest[1200];
    if (snprintf(rest, sizeof(rest), "%s", path) >= (int)sizeof(rest))
        return 0;

    /* Anchor: "/" for absolute paths, "." otherwise (a "ux0:" style prefix
     * simply fails to match and the path is returned unchanged). */
    const char *p = rest;
    if (p[0] == '/') {
        snprintf(resolved, sizeof(resolved), "/");
        while (*p == '/')
            p++;
    } else {
        snprintf(resolved, sizeof(resolved), ".");
    }

    int complete = 1;
    while (*p) {
        char comp[256];
        size_t n = 0;
        while (p[n] && p[n] != '/')
            n++;
        if (n == 0) {   /* repeated slash */
            p++;
            continue;
        }
        if (n >= sizeof(comp))
            return 0;
        memcpy(comp, p, n);
        comp[n] = 0;
        p += n;
        while (*p == '/')
            p++;

        if (strcmp(comp, ".") == 0)
            continue;
        if (strcmp(comp, "..") == 0) {
            char *slash = strrchr(resolved, '/');
            if (slash && slash != resolved)
                *slash = 0;
            else
                snprintf(resolved, sizeof(resolved), "%s", resolved[0] == '/' ? "/" : ".");
            continue;
        }

        /* Exact child first, then a case-insensitive directory scan. */
        char candidate[1400];
        struct stat st;
        snprintf(candidate, sizeof(candidate), "%s/%s", resolved, comp);
        if (stat(candidate, &st) != 0) {
            DIR *dir = opendir(resolved);
            int found = 0;
            if (dir) {
                struct dirent *e;
                while ((e = readdir(dir)) != NULL) {
                    if (strcasecmp(e->d_name, comp) == 0) {
                        snprintf(comp, sizeof(comp), "%s", e->d_name);
                        found = 1;
                        break;
                    }
                }
                closedir(dir);
            }
            if (!found) {
                complete = 0;
                /* Append this and the remaining components unchanged. */
                size_t used = strlen(resolved);
                snprintf(resolved + used, sizeof(resolved) - used, "/%s", comp);
                if (*p) {
                    used = strlen(resolved);
                    snprintf(resolved + used, sizeof(resolved) - used, "/%s", p);
                }
                break;
            }
        }
        size_t used = strlen(resolved);
        if (used + 1 + strlen(comp) >= sizeof(resolved))
            return 0;
        snprintf(resolved + used, sizeof(resolved) - used, "%s%s",
                 used && resolved[used - 1] == '/' ? "" : "/", comp);
    }

    /* Drop the "./" anchor again for relative paths. */
    const char *out = resolved;
    if (out[0] == '.' && out[1] == '/')
        out += 2;
    if (snprintf(path, size, "%s", out) >= (int)size)
        return 0;
    return complete;
}
