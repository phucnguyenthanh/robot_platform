/**
 * @file tc_runner.c
 * @brief Runs the test cases, prints results, exports JSON.
 *
 *   test_rc [--json out.json] [--vectors out.txt] [--filter TC-PRO] [--list]
 */
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "tc.h"

int tc_checks_pass;
static int s_fail;

#define MAX_MSG 8
static char s_msgs[MAX_MSG][320];
static int s_nmsg;

void tc_record_fail(const char *file, int line, const char *msg)
{
    s_fail++;
    printf("    FAIL %s:%d: %s\n", file, line, msg);
    if (s_nmsg < MAX_MSG) {
        const char *base = strrchr(file, '/');
        snprintf(s_msgs[s_nmsg++], sizeof s_msgs[0], "%s:%d: %s", base ? base + 1 : file, line, msg);
    }
}

static void json_str(FILE *f, const char *s)
{
    fputc('"', f);
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') {
            fprintf(f, "\\%c", c);
        } else if (c < 0x20) {
            fprintf(f, "\\u%04x", c);
        } else {
            fputc(c, f);
        }
    }
    fputc('"', f);
}

typedef struct {
    const tc_entry_t *list;
    const size_t *n;
} group_t;

int main(int argc, char **argv)
{
    const char *json_path = NULL, *vec_path = NULL, *filter = NULL;
    int list_only = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--json") && i + 1 < argc) {
            json_path = argv[++i];
        } else if (!strcmp(argv[i], "--vectors") && i + 1 < argc) {
            vec_path = argv[++i];
        } else if (!strcmp(argv[i], "--filter") && i + 1 < argc) {
            filter = argv[++i];
        } else if (!strcmp(argv[i], "--list")) {
            list_only = 1;
        }
    }

    const group_t groups[] = {
        {tc_protocol, &tc_protocol_n},         {tc_config_comm, &tc_config_comm_n},
        {tc_control_safety, &tc_control_safety_n}, {tc_drivers, &tc_drivers_n},
        {tc_profiles, &tc_profiles_n},
    };

    FILE *jf = NULL;
    if (json_path) {
        jf = fopen(json_path, "w");
        if (jf) {
            fprintf(jf, "{\"suite\": \"c\", \"results\": [\n");
        }
    }

    int n_tc = 0, n_tc_fail = 0, total_checks = 0;
    for (size_t g = 0; g < sizeof groups / sizeof groups[0]; g++) {
        for (size_t i = 0; i < *groups[g].n; i++) {
            const tc_entry_t *t = &groups[g].list[i];
            if (filter && strncmp(t->id, filter, strlen(filter)) != 0) {
                continue;
            }
            if (list_only) {
                printf("%s  %s\n", t->id, t->title);
                continue;
            }
            tc_checks_pass = 0;
            s_fail = 0;
            s_nmsg = 0;
            clock_t t0 = clock();
            t->fn();
            double ms = 1000.0 * (double)(clock() - t0) / CLOCKS_PER_SEC;
            if (tc_checks_pass + s_fail == 0) {
                tc_record_fail(__FILE__, __LINE__, "test case has no checks");
            }
            const char *status = s_fail ? "FAIL" : "PASS";
            printf("[%s] %-12s %s (%d checks)\n", status, t->id, t->title, tc_checks_pass + s_fail);
            n_tc++;
            n_tc_fail += (s_fail != 0);
            total_checks += tc_checks_pass + s_fail;
            if (jf) {
                fprintf(jf, "%s  {\"id\": ", n_tc > 1 ? ",\n" : "");
                json_str(jf, t->id);
                fprintf(jf, ", \"title\": ");
                json_str(jf, t->title);
                fprintf(jf, ", \"status\": \"%s\", \"checks\": %d, \"failed\": %d, \"duration_ms\": %.2f, \"messages\": [",
                        status, tc_checks_pass + s_fail, s_fail, ms);
                for (int m = 0; m < s_nmsg; m++) {
                    if (m) {
                        fputc(',', jf);
                    }
                    json_str(jf, s_msgs[m]);
                }
                fprintf(jf, "]}");
            }
        }
    }
    if (jf) {
        fprintf(jf, "\n]}\n");
        fclose(jf);
    }
    if (vec_path) {
        tc_write_vectors(vec_path);
    }
    if (!list_only) {
        printf("\n%d test cases, %d passed, %d failed, %d checks\n", n_tc, n_tc - n_tc_fail, n_tc_fail,
               total_checks);
    }
    return n_tc_fail ? 1 : 0;
}
