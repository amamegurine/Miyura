// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "miyura/miyura.h"

#include "runtime/myr_api21.h"

#include <cstring>
#include <utility>
#include <vector>

#include "common/myr_fpenv.h"
#include "common/myr_model.h"
#include "runtime/myr_ext_builtin.h"
#include "runtime/myr_ext_registry.h"
#include "runtime/myr_frozen_bridge.h"
#include "runtime/myr_model_build.h"
#include "runtime/myr_update.h"
#include "state/myr_instance.h"

namespace {

// profiles in ascending order, all with both run modes.
const MiyuraProfileInfo kProfiles[3] = {
    {MIYURA_PROFILE_VERSION_1, MIYURA_RUN_MODE_MASK_REFERENCE | MIYURA_RUN_MODE_MASK_FAST, MIYURA_BACKEND_FROZEN, 0u},
    {MIYURA_PROFILE_VERSION_2, MIYURA_RUN_MODE_MASK_REFERENCE | MIYURA_RUN_MODE_MASK_FAST, MIYURA_BACKEND_FROZEN, 0u},
    {MIYURA_PROFILE_VERSION_3, MIYURA_RUN_MODE_MASK_REFERENCE | MIYURA_RUN_MODE_MASK_FAST, MIYURA_BACKEND_NATIVE, 0u},
};

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
constexpr uint32_t kCapsFlags = 0u;
#else
constexpr uint32_t kCapsFlags = MIYURA_CAPS_FLAG_PUBLIC_BUILD;
#endif

using miyura::efail;
using miyura::ErrDetail;

// For a wrong MiyuraDigestSet size in miyura_compute_digests: the offending field is out->struct_size, outside
// MiyuraCreateInfo; no offset within the create info applies.
constexpr uint32_t kDigestSizeField = MIYURA_ERROR_NO_FIELD;

void write_digest_set(const miyura::DigestSet& d, MiyuraDigestSet* out) {
    out->flags = MIYURA_DIGEST_FLAG_MODEL_V2_VALID;
    out->reserved0[0] = 0u;
    out->reserved0[1] = 0u;
    std::memcpy(out->model_v2, d.model_v2, 32);
    std::memcpy(out->topology, d.topology, 32);
    std::memcpy(out->config, d.config, 32);
    std::memcpy(out->params, d.params, 32);
}

// steps 1 to 9. Returns the status; e receives the detail.
// digests_only (miyura_compute_digests): the same checks with out_digests in place of out_inst; profiles 1
// and 2 stop after step 5 with WRONG_PROFILE_FAMILY, and step 8 builds the model and fills the digests only.
MiyuraStatus create_ex_impl(const MiyuraCreateInfo* info, MiyuraInstance** out_inst, MiyuraDigestSet* out_digests,
                            ErrDetail* e) {
    using CI = MiyuraCreateInfo;
    const bool digests_only = out_inst == nullptr;
    // 1
    if (digests_only ? (!out_digests || !info) : !info) {
        if (out_inst) *out_inst = nullptr;
        return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT);
    }
    if (out_inst) *out_inst = nullptr;
    // 2
    if (info->struct_size != sizeof(MiyuraCreateInfo)) {
        return efail(e, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, MYR_OFF(CI, struct_size));
    }
    if (digests_only && out_digests->struct_size != sizeof(MiyuraDigestSet)) {
        return efail(e, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, kDigestSizeField);
    }
    // 3
    if (info->flags != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, flags));
    if (info->reserved0 != 0u) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, reserved0));
    }
    if (info->extension_count == 0u && info->extensions) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, extensions));
    }
    // 4 (every backend is compiled in)
    const uint32_t pv = info->profile_version;
    if (pv < MIYURA_PROFILE_VERSION_1 || pv > MIYURA_PROFILE_VERSION_3) {
        return efail(e, MIYURA_ERR_UNSUPPORTED_PROFILE, MIYURA_STAGE_IDENTITY, MYR_OFF(CI, profile_version));
    }
    // 5 (every profile supports both run modes)
    if (info->run_mode > MIYURA_RUN_MODE_FAST) {
        return efail(e, MIYURA_ERR_UNSUPPORTED_PROFILE, MIYURA_STAGE_IDENTITY, MYR_OFF(CI, run_mode));
    }
    if (digests_only && pv != MIYURA_PROFILE_VERSION_3) {  // frozen digests go through the v1 family
        return efail(e, MIYURA_ERR_WRONG_PROFILE_FAMILY, MIYURA_STAGE_IDENTITY, MYR_OFF(CI, profile_version));
    }
    // 6
    if (pv == MIYURA_PROFILE_VERSION_3) {
        if (!info->model) return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, model));
        if (info->legacy_config) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, legacy_config));
        }
        if (info->legacy_config_size != 0u) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, legacy_config_size));
        }
        const MiyuraStatus xst = miyura::check_extension_selection(info->extensions, info->extension_count, e);
        if (xst != MIYURA_OK) return xst;
        if (info->ext_params) {  // parameter-set structure: before the FP-environment check
            const MiyuraStatus pst =
                miyura::check_param_set(info->ext_params, info->extensions, info->extension_count, e);
            if (pst != MIYURA_OK) return pst;
        }
        const MiyuraStatus hst = miyura::validate_model_head(info->model, e);
        if (hst != MIYURA_OK) return hst;
    } else {
        if (!info->legacy_config) {
            return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, legacy_config));
        }
        if (info->model) return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, model));
        if (info->extension_count != 0u) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, extension_count));
        }
        if (info->extensions) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, extensions));
        }
        if (info->ext_params) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, MYR_OFF(CI, ext_params));
        }
        if (info->legacy_config_size != miyura::frozen_config_size()) {
            return efail(e, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, MYR_OFF(CI, legacy_config_size));
        }
    }
    // 7
    if (!miyura::fp_env_ok()) return efail(e, MIYURA_ERR_INCOMPATIBLE_FP_ENV, MIYURA_STAGE_FP_ENV);
    // 8, 9
    if (digests_only) {
        miyura::Model m;
        const MiyuraStatus st = miyura::build_model(info->model, &m, e);
        if (st != MIYURA_OK) return st;
        std::vector<miyura::ExtBlockRef> blocks(info->extension_count);
        const MiyuraStatus xs = miyura::resolve_ext_params(m, info->extensions, info->extension_count,
                                                           info->ext_params, blocks.data(), e);
        if (xs != MIYURA_OK) return xs;
        miyura::DigestSet d;
        miyura::compute_digest_set(m, pv, info->run_mode, info->extensions, info->extension_count,
                                   info->extension_count ? blocks.data() : nullptr, &d);
        write_digest_set(d, out_digests);
        return MIYURA_OK;
    }
    if (pv == MIYURA_PROFILE_VERSION_3) {
        return miyura::create_native(info->model, info->run_mode, info->extensions, info->extension_count,
                                     info->ext_params, out_inst, e);
    }
    uint32_t cfg_profile = 0u, cfg_mode = 0u;
    miyura::frozen_config_identity(info->legacy_config, &cfg_profile, &cfg_mode);
    if (cfg_profile != pv || cfg_mode != info->run_mode) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_LEGACY_BACKEND);
    }
    int32_t legacy = 0;
    const miyura::FrozenCreate fc = miyura::frozen_create_handle(info->legacy_config, out_inst, &legacy);
    if (fc == miyura::kFrozenNoMemory) return efail(e, MIYURA_ERR_OUT_OF_MEMORY, MIYURA_STAGE_ARGUMENT);
    if (fc == miyura::kFrozenRejected) {
        if (e) e->legacy_status = legacy;
        return efail(e, MIYURA_ERR_LEGACY_BACKEND_REJECTED, MIYURA_STAGE_LEGACY_BACKEND);
    }
    return MIYURA_OK;
}

}  // namespace

namespace miyura {

MiyuraStatus create_native(const MiyuraModelDesc* desc, uint32_t run_mode, const MiyuraExtensionSelect* ext,
                           uint32_t ext_count, const MiyuraExtensionParamSet* ext_params, MiyuraInstance** out,
                           ErrDetail* e) {
    Model m;
    MiyuraStatus st = build_model(desc, &m, e);
    if (st != MIYURA_OK) return st;
    // step 5 / 6: parameter contents after the model checks, before memory
    std::vector<ExtBlockRef> blocks(ext_count);
    st = resolve_ext_params(m, ext, ext_count, ext_params, blocks.data(), e);
    if (st != MIYURA_OK) return st;
    MiyuraInstance* inst = nullptr;
    st = create_instance(static_cast<Model&&>(m), &inst);
    if (st != MIYURA_OK) return efail(e, st, MIYURA_STAGE_ARGUMENT);
    inst->profile_version = MIYURA_PROFILE_VERSION_3;
    inst->run_mode = run_mode;
    if (ext_count > 0u) {
        inst->extensions.assign(ext, ext + ext_count);
        ext_runtime_init(inst, blocks.data(), ext_count);
        ext_runtime_blocks(inst, blocks.data());  // the instance's own copies
    }
    compute_digest_set(inst->model, MIYURA_PROFILE_VERSION_3, run_mode, ext, ext_count,
                       ext_count ? blocks.data() : nullptr, &inst->digests);
    update_work_create(inst);
    *out = inst;
    return MIYURA_OK;
}

}  // namespace miyura

extern "C" {

MIYURA_API MiyuraStatus miyura_create_ex(const MiyuraCreateInfo* info, MiyuraInstance** out_inst, MiyuraErrorInfo* err) {
    ErrDetail d;
    if (!out_inst) {  // step 1; out_inst == nullptr selects the digests-only mode internally
        miyura::write_error_info(err, MIYURA_ERR_INVALID_ARG, d);
        return MIYURA_ERR_INVALID_ARG;
    }
    const MiyuraStatus st = create_ex_impl(info, out_inst, nullptr, &d);
    miyura::write_error_info(err, st, d);
    return st;
}

MIYURA_API MiyuraStatus miyura_compute_digests(const MiyuraCreateInfo* info, MiyuraDigestSet* out, MiyuraErrorInfo* err) {
    ErrDetail d;
    const MiyuraStatus st = create_ex_impl(info, nullptr, out, &d);
    miyura::write_error_info(err, st, d);
    return st;
}

MIYURA_API MiyuraStatus miyura_query_digests(const MiyuraInstance* inst, MiyuraDigestSet* out) {
    if (!inst || !out) return MIYURA_ERR_INVALID_ARG;
    if (miyura::is_frozen_handle(inst)) return MIYURA_ERR_WRONG_PROFILE_FAMILY;
    if (out->struct_size != sizeof(MiyuraDigestSet)) return MIYURA_ERR_STRUCT_SIZE;
    write_digest_set(inst->digests, out);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_query_capabilities(MiyuraCapabilities* out) {
    if (!out) return MIYURA_ERR_INVALID_ARG;
    if (out->struct_size != sizeof(MiyuraCapabilities)) return MIYURA_ERR_STRUCT_SIZE;
    out->abi_major = MIYURA_ABI_MAJOR;
    out->abi_minor = MIYURA_ABI_MINOR;
    out->flags = kCapsFlags;
    out->profile_count = 3u;
    out->profiles = kProfiles;
    out->extensions = miyura::ext_info_table(&out->extension_count);
    out->reserved0 = 0u;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_query_identity(const MiyuraInstance* inst, MiyuraInstanceIdentity* out) {
    if (!inst || !out) return MIYURA_ERR_INVALID_ARG;
    if (out->struct_size != sizeof(MiyuraInstanceIdentity)) return MIYURA_ERR_STRUCT_SIZE;
    const bool frozen = miyura::is_frozen_handle(inst);
    const bool v2 = miyura::is_v2_compatible(inst);
    out->profile_version = inst->profile_version;
    out->run_mode = inst->run_mode;
    out->snapshot_format = frozen ? MIYURA_SNAPSHOT_FORMAT_SOYOGIST
                                  : (v2 ? MIYURA_SNAPSHOT_FORMAT_V2 : MIYURA_SNAPSHOT_FORMAT_V3);
    out->state_layout_version = frozen ? 0u : 1u;
    out->extension_count = frozen ? 0u : static_cast<uint32_t>(inst->extensions.size());
    out->flags = (v2 ? MIYURA_IDENTITY_FLAG_V2_COMPATIBLE : 0u) | (frozen ? MIYURA_IDENTITY_FLAG_FROZEN_BACKEND : 0u);
    out->reserved0 = 0u;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_read_extension_stats(const MiyuraInstance* inst, uint32_t extension_id, int32_t object,
                                                    void* out, uint32_t size) {
    if (!inst || !out) return MIYURA_ERR_INVALID_ARG;
    if (miyura::is_frozen_handle(inst)) return MIYURA_ERR_WRONG_PROFILE_FAMILY;
    if (size != sizeof(miyura::ExtStats)) return MIYURA_ERR_STRUCT_SIZE;
    const miyura::ExtRuntime& rt = inst->ext;
    const miyura::ExtSlot* slot = nullptr;
    for (const miyura::ExtSlot& s : rt.slots)
        if (s.d->id == extension_id) slot = &s;
    if (!slot || slot->d->stats_scope == 0u) return MIYURA_ERR_UNSUPPORTED_EXTENSION;
    const uint32_t chains = inst->model.chain_count;
    if (object < -1 || (object >= 0 && static_cast<uint32_t>(object) >= chains)) return MIYURA_ERR_INVALID_ARG;
    const miyura::ExtStats* rec = rt.stats.data() + slot->stats_off;
    miyura::ExtStats r{};
    if (object >= 0) {
        if ((slot->d->stats_scope & miyura::kStatsChain) == 0u) return MIYURA_ERR_INVALID_ARG;
        r = rec[1u + static_cast<uint32_t>(object)];
    } else if (slot->d->stats_scope & miyura::kStatsInstance) {
        r = rec[0];
    } else {  // per-chain statistics summed (X5: the policy and the fade as maxima)
        const bool x5 = extension_id == miyura::kExtX5;
        for (uint32_t c = 0; c < chains; ++c) {
            const miyura::ExtStats& q = rec[1u + c];
            for (uint32_t w = 0; w < 2u; ++w) {
                if (x5) r.w[w] = q.w[w] > r.w[w] ? q.w[w] : r.w[w];
                else miyura::stats_add(r, r.w[w], q.w[w]);
            }
            if (x5) miyura::stats_add(r, r.w[2], q.w[2]);
            else r.w[2] = q.w[2] > r.w[2] ? q.w[2] : r.w[2];  // non-negative float maxima compare as bits
            r.flags |= q.flags;
        }
    }
    std::memcpy(out, &r, sizeof r);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_query_extensions(const MiyuraInstance* inst,
                                                MiyuraExtensionSelect* out,
                                                uint32_t cap,
                                                uint32_t* out_count) {
    if (!inst || !out_count || (cap > 0u && !out)) return MIYURA_ERR_INVALID_ARG;
    const uint32_t n = miyura::is_frozen_handle(inst) ? 0u : static_cast<uint32_t>(inst->extensions.size());
    if (cap < n) {
        *out_count = n;  // the one failure write-out of this call
        return MIYURA_ERR_BUFFER_TOO_SMALL;
    }
    for (uint32_t i = 0; i < n; ++i) out[i] = inst->extensions[i];
    *out_count = n;
    return MIYURA_OK;
}

}  // extern "C"
