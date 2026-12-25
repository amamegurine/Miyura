// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS 1
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "miyura_rig/miyura_rig.h"

#ifndef MIYURA_RIG_PRESET_DIR
#define MIYURA_RIG_PRESET_DIR "rig/presets"
#endif

static int g_fail = 0;
#define CHECK(c)                                                       \
    do {                                                               \
        if (!(c)) {                                                    \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);        \
            ++g_fail;                                                  \
        }                                                              \
    } while (0)

static char* read_file(const char* name, size_t* len) {
    char path[512];
    FILE* f;
    char* buf;
    long n;
    snprintf(path, sizeof path, "%s/%s", MIYURA_RIG_PRESET_DIR, name);
    f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    n = ftell(f);
    fseek(f, 0, SEEK_SET);
    buf = (char*)malloc((size_t)n + 1u);
    if (buf && fread(buf, 1, (size_t)n, f) != (size_t)n) {
        free(buf);
        buf = NULL;
    }
    fclose(f);
    if (buf) {
        buf[n] = '\0';
        *len = (size_t)n;
    }
    return buf;
}

enum { BONES = 7 };

int main(void) {
    MiyuraRigVersionInfo ver;
    MiyuraRigContext* ctx = NULL;
    MiyuraRigSession* sess = NULL;
    MiyuraRigError err;
    size_t plen = 0, rlen = 0;
    char* presets = read_file("default_presets.json", &plen);
    char* rules = read_file("naming_rules.json", &rlen);
    int i, f;

    CHECK(presets && rules);
    if (!presets || !rules) return 1;

    memset(&ver, 0, sizeof ver);
    ver.struct_size = sizeof ver;
    CHECK(miyura_rig_query_version(&ver) == MIYURA_RIG_OK);
    CHECK(ver.abi_major == MIYURA_RIG_ABI_MAJOR && ver.abi_minor == MIYURA_RIG_ABI_MINOR);
    CHECK(ver.core_abi_major == 2u);
    ver.struct_size = 4;
    CHECK(miyura_rig_query_version(&ver) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_query_version(NULL) == MIYURA_RIG_ERR_NULL_POINTER);

    CHECK(miyura_rig_create(&ctx) == MIYURA_RIG_OK);
    memset(&err, 0, sizeof err);
    err.struct_size = sizeof err;

    /* schema v1 documents are refused with the fixed message */
    {
        const char* v1 = "{\"schema_version\": 1, \"presets\": []}";
        CHECK(miyura_rig_load_presets(ctx, v1, strlen(v1), &err) == MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
        CHECK(strcmp(err.message, MIYURA_RIG_SCHEMA_V1_MESSAGE) == 0);
    }
    CHECK(miyura_rig_load_presets(ctx, presets, plen, &err) == MIYURA_RIG_OK);
    CHECK(miyura_rig_load_rules(ctx, rules, rlen, &err) == MIYURA_RIG_OK);

    {
        MiyuraRigHostConvention hc;
        MiyuraRigBoneEntry ent[BONES];
        float rest[BONES * 16];
        float head[BONES * 3], tail[BONES * 3];
        const char* names[BONES] = {"root", "hair_0", "hair_1", "hair_2", "hair_3", "hair_4", "hair_5"};
        MiyuraRigSkeletonDesc sd;
        MiyuraRigBuildOptions bo;
        MiyuraRigModelCounts mc;
        MiyuraRigSessionConfig cfg;
        MiyuraRigStepOptions so;
        MiyuraRigSessionInfo si;
        float q[BONES * 4], p[BONES * 3];
        float in[BONES * 16];
        uint32_t chains = 0;

        memset(&hc, 0, sizeof hc);
        hc.struct_size = sizeof hc;
        hc.axis_map[0] = hc.axis_map[4] = hc.axis_map[8] = 1.0;
        hc.unit_scale = 1.0;
        CHECK(miyura_rig_set_host_convention(ctx, &hc, &err) == MIYURA_RIG_OK);

        for (i = 0; i < BONES; ++i) {
            const float y = i == 0 ? 1.5f : 1.5f - 0.08f * (float)(i - 1) - 0.0f;
            const float y1 = i == 0 ? 1.5f : y - 0.08f;
            memset(&rest[i * 16], 0, 16 * sizeof(float));
            rest[i * 16 + 0] = rest[i * 16 + 5] = rest[i * 16 + 10] = rest[i * 16 + 15] = 1.0f;
            rest[i * 16 + 3] = 0.0f;
            rest[i * 16 + 7] = y;
            head[i * 3] = 0.0f; head[i * 3 + 1] = y; head[i * 3 + 2] = 0.0f;
            tail[i * 3] = 0.0f; tail[i * 3 + 1] = i == 0 ? 1.45f : y1; tail[i * 3 + 2] = 0.0f;
            ent[i].name = names[i];
            ent[i].name_len = strlen(names[i]);
            ent[i].parent = i == 0 ? -1 : i - 1;
            ent[i].flags = 0;
        }
        memset(&sd, 0, sizeof sd);
        sd.struct_size = sizeof sd;
        sd.bone_count = BONES;
        sd.bones = ent;
        sd.rest_matrices = rest;
        sd.head_positions = head;
        sd.tail_positions = tail;
        CHECK(miyura_rig_load_skeleton(ctx, &sd, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_discover_chains(ctx, 0u, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_get_chain_count(ctx, &chains) == MIYURA_RIG_OK);
        CHECK(chains >= 1u);

        memset(&bo, 0, sizeof bo);
        bo.struct_size = sizeof bo;
        CHECK(miyura_rig_build_model(ctx, &bo, &err) == MIYURA_RIG_OK);
        memset(&mc, 0, sizeof mc);
        mc.struct_size = sizeof mc;
        CHECK(miyura_rig_query_model_counts(ctx, &mc) == MIYURA_RIG_OK);
        CHECK(mc.chain_count >= 1u);

        CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_create(ctx, &cfg, &sess, &err) == MIYURA_RIG_OK);
        memset(&si, 0, sizeof si);
        si.struct_size = sizeof si;
        CHECK(miyura_rig_session_query_info(sess, &si) == MIYURA_RIG_OK);
        CHECK(si.output_bone_count > 0u && si.output_bone_count <= BONES);

        memcpy(in, rest, sizeof in);
        CHECK(miyura_rig_step_options_default(&so) == MIYURA_RIG_OK);
        so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
        for (f = 0; f < 10; ++f) {
            CHECK(miyura_rig_session_step_online(sess, in, NULL, &so, q, p, &err) == MIYURA_RIG_OK);
            so.flags = 0u;
            so.frame_index = (uint64_t)(f + 1);
        }
        for (i = 0; i < (int)si.output_bone_count; ++i) {
            const float n = q[i * 4] * q[i * 4] + q[i * 4 + 1] * q[i * 4 + 1] + q[i * 4 + 2] * q[i * 4 + 2] + q[i * 4 + 3] * q[i * 4 + 3];
            CHECK(n > 0.999f && n < 1.001f);
        }

        /* misuse is reported, not crashed on */
        so.struct_size = 8;
        CHECK(miyura_rig_session_step_online(sess, in, NULL, &so, q, p, &err) != MIYURA_RIG_OK);
        CHECK(miyura_rig_session_step_online(NULL, in, NULL, NULL, q, p, &err) == MIYURA_RIG_ERR_NULL_POINTER);
        err.struct_size = 3;
        CHECK(miyura_rig_load_rules(ctx, rules, rlen, &err) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    }

    CHECK(miyura_rig_session_destroy(sess) == MIYURA_RIG_OK);
    CHECK(miyura_rig_destroy(ctx) == MIYURA_RIG_OK);
    free(presets);
    free(rules);
    if (g_fail == 0) printf("test_rig_abi_c: ok\n");
    return g_fail == 0 ? 0 : 1;
}
