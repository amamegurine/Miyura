// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
/* miyura_rig 公开头文件按纯 C11 编译；布局静态断言在 C 下同样生效。并做一次 C 侧调用。 */
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "miyura_rig/miyura_rig.h"

static const char kRules[] =
    "{\"schema_version\":1,\"rules\":[{\"name\":\"skirt\",\"patterns\":[\"tok:skirt\"],\"preset\":\"skirt\"}],"
    "\"non_physical\":[\"tok:ik\"]}";
static const char kPresets[] =
    "{\"schema_version\":1,\"presets\":[{\"name\":\"skirt\","
    "\"chain\":{\"gravity\":1,\"stiffness\":0.5,\"air_resistance\":0.1,\"wetness\":0,\"wind_coeff\":0.5,"
    "\"chain_friction\":0.2,\"move_cancel\":0,\"collision_mode\":1},"
    "\"nodes\":{\"collision_radius\":0.03,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-0.5,-0.5],"
    "\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0,\"directional_force_scale\":1}}]}";

int main(void) {
    MiyuraRigVersionInfo info;
    MiyuraRigContext* ctx = NULL;
    MiyuraRigError err;
    MiyuraRigClassifyResult cr;
    MiyuraRigCounts counts;
    float curve[3];
    char buf[32];
    size_t needed = 0;
    int32_t idx = -2;

    memset(&info, 0, sizeof info);
    info.struct_size = (uint32_t)sizeof info;
    if (miyura_rig_query_version(&info) != MIYURA_RIG_OK) return 1;
    if (info.abi_major != 1u || info.abi_minor != 5u || info.build_id == NULL || info.build_id[0] == '\0') return 2;
    if (miyura_rig_query_version(NULL) != MIYURA_RIG_ERR_NULL_POINTER) return 3;
    if (miyura_rig_destroy(NULL) != MIYURA_RIG_OK) return 4;
    if (miyura_rig_create(&ctx) != MIYURA_RIG_OK || ctx == NULL) return 5;

    memset(&err, 0, sizeof err);
    err.struct_size = (uint32_t)sizeof err;
    if (miyura_rig_load_rules(ctx, kRules, sizeof kRules - 1, &err) != MIYURA_RIG_OK) return 6;
    if (miyura_rig_load_presets(ctx, kPresets, sizeof kPresets - 1, &err) != MIYURA_RIG_OK) return 7;

    memset(&counts, 0, sizeof counts);
    counts.struct_size = (uint32_t)sizeof counts;
    if (miyura_rig_query_counts(ctx, &counts) != MIYURA_RIG_OK) return 8;
    if (counts.rule_count != 1u || counts.non_physical_count != 1u || counts.preset_count != 1u) return 9;

    memset(&cr, 0, sizeof cr);
    cr.struct_size = (uint32_t)sizeof cr;
    if (miyura_rig_classify_name(ctx, "J_Skirt_L_01", 12, &cr) != MIYURA_RIG_OK) return 10;
    if (!cr.matched || cr.rule_index != 0 || cr.side != MIYURA_RIG_SIDE_LEFT || cr.preset_index != 0) return 11;
    if (miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NAME, 0, NULL, 0, &needed) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
        return 12;
    if (needed != 5 || needed >= sizeof buf) return 13;
    if (miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NAME, 0, buf, sizeof buf, &needed) != MIYURA_RIG_OK) return 14;
    if (strcmp(buf, "skirt") != 0) return 15;
    if (miyura_rig_find_preset(ctx, "skirt", 5, &idx) != MIYURA_RIG_OK || idx != 0) return 16;
    if (miyura_rig_find_preset(ctx, "nope", 4, &idx) != MIYURA_RIG_ERR_NOT_FOUND || idx != -1) return 17;
    if (miyura_rig_sample_curve(ctx, 0, MIYURA_RIG_CURVE_COLLISION_RADIUS, 3, NULL, curve, &err) != MIYURA_RIG_OK) return 18;
    if (curve[0] != 0.03f || curve[2] != 0.03f) return 19;

    /* 错误定位：未知字段 */
    {
        static const char bad[] = "{\"schema_version\":1,\"rules\":[],\"zzz\":1}";
        if (miyura_rig_load_rules(ctx, bad, sizeof bad - 1, &err) != MIYURA_RIG_ERR_SCHEMA) return 20;
        if (err.code != MIYURA_RIG_CODE_UNKNOWN_FIELD || strcmp(err.path, "/zzz") != 0) return 21;
    }
    /* 风 */
    {
        MiyuraRigWindParams wp;
        float base[3] = {0, 0, 0};
        float out[2 * 2 * 3];
        memset(&wp, 0, sizeof wp);
        wp.struct_size = (uint32_t)sizeof wp;
        wp.seed = 1;
        wp.frequency = 0.1f;
        wp.amplitude = 1.0f;
        wp.sync = 1.0f;
        {
            float bases[6] = {0, 0, 0, 0, 0, 0};
            if (miyura_rig_sample_wind(&wp, bases, 2, 0, 2, out, &err) != MIYURA_RIG_OK) return 22;
        }
        (void)base;
    }
    /* rig ABI 1.4 常量与单链碰撞开关纯 C11 核验 */
    if (MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS != 2u || MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED != 8u ||
        MIYURA_RIG_SEL_DROP_DISABLED != 6u)
        return 23;
    if (miyura_rig_set_chain_collision_enabled(NULL, 0u, 0u) != MIYURA_RIG_ERR_NULL_POINTER) return 24;
    if (miyura_rig_set_chain_collision_enabled(ctx, 0u, 0u) != MIYURA_RIG_ERR_WRONG_STATE) return 25;
    miyura_rig_destroy(ctx);

    /* 会话层纯 C11 编译与最小配置/错误入口核验 */
    {
        MiyuraRigSessionConfig scfg;
        MiyuraRigSessionInfo sinfo;
        MiyuraRigFrameInfo finfo;
        MiyuraRigFrameStats fstats;
        MiyuraRigSession* sess = NULL;

        memset(&scfg, 0, sizeof scfg);
        scfg.struct_size = (uint32_t)sizeof scfg;
        if (miyura_rig_session_config_default(&scfg) != MIYURA_RIG_OK) return 23;
        if (scfg.default_time_scale != 1.0f || scfg.time_policy != MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP) return 24;

        memset(&sinfo, 0, sizeof sinfo);
        sinfo.struct_size = (uint32_t)sizeof sinfo;
        memset(&finfo, 0, sizeof finfo);
        finfo.struct_size = (uint32_t)sizeof finfo;
        memset(&fstats, 0, sizeof fstats);
        fstats.struct_size = (uint32_t)sizeof fstats;

        if (miyura_rig_session_destroy(NULL) != MIYURA_RIG_OK) return 25;
        if (miyura_rig_session_create(NULL, &scfg, &sess, &err) != MIYURA_RIG_ERR_NULL_POINTER) return 26;
        if (miyura_rig_session_query_info(NULL, &sinfo) != MIYURA_RIG_ERR_NULL_POINTER) return 27;
        if (miyura_rig_session_update_params(NULL, NULL, &err) != MIYURA_RIG_ERR_NULL_POINTER) return 28;
        /* rig ABI 1.5 会话地面（G1）：布局与空指针入口 */
        {
            MiyuraRigGround gr;
            memset(&gr, 0, sizeof gr);
            gr.struct_size = (uint32_t)sizeof gr;
            if (sizeof gr != 64u || offsetof(MiyuraRigGround, point) != 8u || offsetof(MiyuraRigGround, normal) != 32u ||
                offsetof(MiyuraRigGround, margin) != 56u || MIYURA_RIG_GROUND_FLAG_ENABLED != 1u)
                return 29;
            if (miyura_rig_session_set_ground(NULL, &gr, &err) != MIYURA_RIG_ERR_NULL_POINTER) return 30;
            if (miyura_rig_session_get_ground(NULL, &gr, &err) != MIYURA_RIG_ERR_NULL_POINTER) return 31;
        }
    }

    printf("C11 rig ABI ok: %s\n", info.build_id);
    return 0;
}
