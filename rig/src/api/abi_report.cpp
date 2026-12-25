// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "api/abi_util.h"
#include "build/build_internal.h"
#include "schema/ext_registry.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

// Minimal JSON writer: objects / arrays with automatic commas, strings escaped, numbers in the C locale.
struct Json {
    std::string s;
    std::vector<bool> first{true};
    void sep() {
        if (!first.back()) s += ',';
        first.back() = false;
    }
    void key(const char* k) {
        sep();
        str_raw(k);
        s += ':';
        first.back() = true;  // the value that follows needs no comma
    }
    void str_raw(const std::string& v) {
        s += '"';
        for (unsigned char ch : v) {
            if (ch == '"' || ch == '\\') {
                s += '\\';
                s += static_cast<char>(ch);
            } else if (ch < 0x20u) {
                char b[8];
                std::snprintf(b, sizeof b, "\\u%04x", ch);
                s += b;
            } else {
                s += static_cast<char>(ch);
            }
        }
        s += '"';
    }
    void open(char c) {
        sep();
        s += c;
        first.push_back(true);
    }
    void close(char c) {
        first.pop_back();
        s += c;
    }
    void str(const std::string& v) {
        sep();
        str_raw(v);
    }
    void num(double v) {
        sep();
        char b[32];
        std::snprintf(b, sizeof b, "%.9g", v);
        s += b;
    }
    void i64(long long v) {
        sep();
        s += std::to_string(v);
    }
    void boolean(bool v) {
        sep();
        s += v ? "true" : "false";
    }
    // key + value helpers
    void kstr(const char* k, const std::string& v) { key(k), str(v); }
    void knum(const char* k, double v) { key(k), num(v); }
    void kint(const char* k, long long v) { key(k), i64(v); }
    void kbool(const char* k, bool v) { key(k), boolean(v); }
    void kopen(const char* k, char c) {
        key(k);
        open(c);
    }
};

const char* source_name(uint32_t s) {
    static const char* const n[] = {"skin_fit", "bone_fit", "host", "pmx", "vrm", "world", "asset"};
    return s < 7u ? n[s] : "unknown";
}
const char* mode_name(uint32_t m) {
    return m == MIYURA_RIG_EXT_MODE_ON ? "on" : m == MIYURA_RIG_EXT_MODE_OFF ? "off" : "inherit";
}
const char* x2_source_name(uint32_t s) {
    return s == MIYURA_RIG_X2_SOURCE_AUTO ? "auto" : s == MIYURA_RIG_X2_SOURCE_JOINT ? "joint" : "declared";
}
float f32(uint32_t w) {
    float v;
    std::memcpy(&v, &w, 4u);
    return v;
}
const BuiltModel::ExtBlock* block(const BuiltModel& m, uint32_t id) {
    for (const BuiltModel::ExtBlock& b : m.ext)
        if (b.id == id) return &b;
    return nullptr;
}

void preflight(const Context& c, Json& j) {
    j.kopen("preflight", '{');
    j.kint("discovered_chains", static_cast<long long>(c.chains.size()));
    j.kbool("built", c.built);
    if (c.built) {
        j.kint("core_chains", c.model.chain_count);
        j.kint("sheets", c.model.sheet_count);
        j.kint("colliders", static_cast<long long>(c.model.colliders.size()));
    }
    j.kbool("humanoid", c.frame.human);
    j.knum("body_height_m", c.frame.valid ? c.frame.H : 0.0);
    j.knum("nominal_frame_dt", c.nominal_frame_dt);
    j.kbool("pmx_mode", c.phys.active);
    j.kopen("skipped", '[');
    for (size_t k = 0; k < c.chains.size(); ++k) {
        const ChainTopo& t = c.chains[k];
        if (t.skip_reason == 0u || t.skip_reason == MIYURA_RIG_SKIP_SHEET_MISMATCH) continue;
        j.open('{');
        j.kint("chain", static_cast<long long>(k));
        j.kstr("root", c.skel.bones[t.bones[0]].name);
        j.kint("reason", t.skip_reason);
        j.close('}');
    }
    j.close(']');
    j.close('}');
}

void fit(const Context& c, Json& j) {
    j.kopen("fit", '{');
    j.kopen("colliders", '[');
    for (size_t k = 0; k < c.model.colliders.size(); ++k) {
        const Collider& x = c.model.colliders[k];
        j.open('{');
        j.kint("index", static_cast<long long>(k));
        j.kstr("source", source_name(x.source));
        j.kint("bone_a", x.bone_a);
        j.kint("bone_b", x.bone_b);
        j.knum("fit_radius_m", x.fit_radius);
        j.knum("effective_radius_m", x.effective);
        j.kint("layer", x.zone);
        j.kbool("overridden", x.overridden);
        j.close('}');
    }
    j.close(']');
    j.close('}');
}

void sources(const Context& c, Json& j) {
    j.kopen("sources", '{');
    long long n[7] = {0, 0, 0, 0, 0, 0, 0};
    for (const Collider& x : c.model.colliders)
        if (x.source < 7u) ++n[x.source];
    j.kopen("counts", '{');
    for (uint32_t s = 0; s < 7u; ++s) j.kint(source_name(s), n[s]);
    j.close('}');
    j.kopen("fit_skipped_bones", '[');  // fitted colliders dropped where a native primitive covers the bone
    for (uint32_t b : c.model.fit_skipped_bones) j.i64(b);
    j.close(']');
    j.close('}');
}

void selection(const Context& c, Json& j) {
    const std::vector<Preset>& ps = c.presets.presets;
    auto pname = [&](int32_t i) { return i >= 0 && static_cast<size_t>(i) < ps.size() ? ps[static_cast<size_t>(i)].name : std::string(); };
    j.kopen("selection", '{');
    j.kopen("chains", '[');
    for (size_t k = 0; k < c.chains.size(); ++k) {
        const ChainTopo& t = c.chains[k];
        j.open('{');
        j.kint("chain", static_cast<long long>(k));
        j.kstr("root", c.skel.bones[t.bones[0]].name);
        j.kstr("requested_preset", pname(t.preset_index));
        j.kstr("effective_preset", pname(t.effective_preset));
        j.kstr("category", t.preset_index >= 0 ? category_name(ps[static_cast<size_t>(t.preset_index)].category) : "");
        j.kint("core_chain", t.core_chain_index);
        j.kint("sheet", t.sheet_index);
        j.kint("group", t.group_id);
        j.kint("column", t.group_column);
        j.kint("group_flags", t.group_flags);
        j.kint("retreat", t.retreat_reason);
        if (t.retreat_reason != MIYURA_RIG_RETREAT_NONE && t.preset_index >= 0 && t.effective_preset >= 0) {
            // settings the user changed in the cloth preset: those that reach the chain, and those a chain has nothing for
            Preset q;
            const RetreatFields f = retreat_preset(ps[static_cast<size_t>(t.preset_index)], ps[static_cast<size_t>(t.effective_preset)], q);
            j.kopen("retreat_carried", '[');
            for (const char* n : f.carried) j.str(n);
            j.close(']');
            j.kopen("retreat_ignored", '[');
            for (const char* n : f.ignored) j.str(n);
            j.close(']');
        }
        // weightless end bones cut off at discovery; the first one still gives the tail node
        j.kint("trimmed_end_bones", t.trimmed_bones);
        j.kstr("tail_from", t.tail_bone >= 0 ? c.skel.bones[static_cast<size_t>(t.tail_bone)].name : std::string());
        j.close('}');
    }
    j.close(']');
    j.close('}');
}

void warnings(const Context& c, Json& j) {
    const BuiltModel& m = c.model;
    j.kopen("warnings", '[');
    auto w = [&](const char* kind) {
        j.open('{');
        j.kstr("kind", kind);
    };
    // initial interpenetration (push-out diagnostics) and no reachable collider after the masks, per core body
    std::vector<long long> buried(m.bodies.size(), 0), clamped(m.bodies.size(), 0);
    for (const PushoutRow& p : m.pushouts) {
        const size_t bi = p.body_kind == MIYURA_BODY_KIND_CHAIN ? p.body_index : m.chain_count + p.body_index;
        if (bi >= m.bodies.size()) continue;
        if (p.flags & MIYURA_RIG_PUSHOUT_FLAG_DISABLED_FULLY_BURIED) ++buried[bi];
        if (p.flags & MIYURA_RIG_PUSHOUT_FLAG_CAP_CLAMPED) ++clamped[bi];
    }
    for (size_t bi = 0; bi < m.bodies.size(); ++bi) {
        const BuiltBody& b = m.bodies[bi];
        const uint32_t rc = b.src_chains.empty() ? 0u : b.src_chains[0];
        if (buried[bi] || clamped[bi]) {
            w("initial_penetration");
            j.kint("chain", rc);
            j.kint("buried_nodes", buried[bi]);
            j.kint("clamped_nodes", clamped[bi]);
            j.close('}');
        }
        bool any = false;
        for (const Collider& x : m.colliders) any = any || (x.zone & b.layer_mask) != 0u;
        if (!any && !m.colliders.empty()) {
            w("no_collider_after_masks");
            j.kint("chain", rc);
            j.close('}');
        }
    }
    for (size_t k = 0; k < c.chains.size(); ++k) {
        const uint32_t bw = c.chains[k].build_warn;
        if (bw & kWarnFilterMerged) {
            w("sheet_filter_merged");
            j.kint("chain", static_cast<long long>(k));
            j.close('}');
        }
        if (bw & kWarnExcludeIgnored) {
            w("sheet_node_exclude_ignored");
            j.kint("chain", static_cast<long long>(k));
            j.close('}');
        }
    }
    // user declarations that no longer meet a chain root of the current discovery
    auto known_root = [&](const std::string& r) {
        for (const ChainTopo& t : c.chains)
            if (c.skel.bones[t.bones[0]].name == r) return true;
        return false;
    };
    auto stale = [&](const char* what, const std::string& root) {
        if (known_root(root)) return;
        w("stale_declaration");
        j.kstr("what", what);
        j.kstr("root", root);
        j.close('}');
    };
    for (const ChainFilter& f : c.chain_filters) stale("chain_filter", f.root);
    for (const RefBone& r : c.ref_bones) stale("reference_bone", r.root);
    for (const X2Decl& d : c.x2_decl) {
        stale("x2_link", d.root_a);
        stale("x2_link", d.root_b);
    }
    if (m.x2_decl_dropped) {
        w("x2_declarations_not_applied");
        j.kint("count", m.x2_decl_dropped);
        j.close('}');
    }
    if (block(m, 9u) && (m.x9_degraded || m.x9_merged)) {
        w("x9_degraded");
        j.kint("actions", m.x9_degraded);
        j.kint("merged_skirt_groups", m.x9_merged);
        j.close('}');
    }
    j.close(']');
}

void extensions(const Context& c, Json& j) {
    const BuiltModel& m = c.model;
    auto rc_of = [&](uint32_t core) { return static_cast<long long>(m.bodies[core].src_chains[0]); };
    j.kopen("extensions", '{');
    j.kopen("enabled", '[');
    for (const BuiltModel::ExtBlock& b : m.ext) {
        j.open('{');
        j.kint("id", b.id);
        j.kint("version", b.version);
        j.kint("rule_version", ext_def(b.reg).rule_version);
        j.kstr("mode", mode_name(c.ext.mode[b.reg]));
        j.close('}');
    }
    j.close(']');
    // X2
    j.kopen("x2_links", '[');
    if (block(m, 2u)) {
        size_t r = 0;
        for (const BuiltModel::X2Eff& x : m.x2_links) {
            j.open('{');
            j.kint("chain_a", x.link.a);
            j.kint("chain_b", x.link.b);
            j.kint("first_depth", x.link.first);
            j.kint("pair_count", x.link.n);
            j.knum("stiffness", x.link.k);
            j.knum("max_stretch_ratio", x.link.rho);
            j.kopen("rest", '[');
            for (uint32_t k = 0; k < x.link.n && r < m.x2_rest.size(); ++k) j.num(m.x2_rest[r++]);
            j.close(']');
            j.kstr("source", x2_source_name(x.source));
            j.close('}');
        }
    }
    j.close(']');
    // X5: 9 words per core chain after the 4-word header
    j.kopen("x5_chains", '[');
    if (const BuiltModel::ExtBlock* b = block(m, 5u)) {
        for (uint32_t cc = 0; cc < m.chain_count; ++cc) {
            const size_t r = 4u + 9u * cc;
            if (r + 9u > b->words.size()) break;
            const uint32_t slot = b->words[r + 6u];
            const int32_t pi = m.bodies[cc].preset_index;
            j.open('{');
            j.kint("chain", rc_of(cc));
            j.kint("policy", b->words[r + 7u]);
            j.knum("thr_t", f32(b->words[r + 4u]));
            j.knum("thr_r", f32(b->words[r + 5u]));
            j.kint("fade_frames", b->words[r + 8u]);
            j.knum("blend_weight", f32(b->words[r + 3u]));
            j.kint("reference_bone", slot < m.root_slot_bone.size() ? static_cast<long long>(m.root_slot_bone[slot]) : -1);
            j.kstr("source", pi >= 0 && body_preset(c.presets, m, m.bodies[cc]).ext_set[1] != 0u ? "preset" : "rule");
            j.close('}');
        }
    }
    j.close(']');
    // X5 sheet records (header word 2), after the chain records
    if (const BuiltModel::ExtBlock* b = block(m, 5u)) {
        const uint32_t ns = b->words.size() > 2u ? b->words[2] : 0u;
        if (ns != 0u) {
            j.kopen("x5_sheets", '[');
            for (uint32_t s = 0; s < ns; ++s) {
                const size_t r = 4u + 9u * (static_cast<size_t>(m.chain_count) + s);
                if (r + 9u > b->words.size()) break;
                const int32_t pi = m.bodies[m.chain_count + s].preset_index;
                j.open('{');
                j.kint("sheet", s);
                j.kint("policy", b->words[r + 7u]);
                j.knum("thr_t", f32(b->words[r + 4u]));
                j.knum("thr_r", f32(b->words[r + 5u]));
                j.kint("fade_frames", b->words[r + 8u]);
                j.kstr("source", pi >= 0 && body_preset(c.presets, m, m.bodies[m.chain_count + s]).ext_set[1] != 0u ? "preset"
                                                                                                                  : "rule");
                j.close('}');
            }
            j.close(']');
        }
    }
    // X9: 5 words per core chain after the 4-word header
    j.kopen("x9_chains", '[');
    const BuiltModel::ExtBlock* b9 = block(m, 9u);
    if (b9) {
        for (uint32_t cc = 0; cc < m.chain_count; ++cc) {
            const size_t r = 4u + 5u * cc;
            if (r + 5u > b9->words.size()) break;
            if ((b9->words[r] | b9->words[r + 1u]) == 0u) continue;
            j.open('{');
            j.kint("chain", rc_of(cc));
            j.kint("group_mask", b9->words[r]);
            j.kint("collide_mask", b9->words[r + 1u]);
            j.kbool("segments", (b9->words[r + 3u] & 1u) != 0u);
            j.kbool("shell", (b9->words[r + 3u] & 2u) != 0u);
            j.kstr("source", cc < m.x9_auto.size() && m.x9_auto[cc] ? "rule" : "preset");
            j.close('}');
        }
    }
    j.close(']');
    j.kint("x9_pairs_estimate", b9 ? static_cast<long long>(m.x9_pairs_estimate) : 0);
    j.kopen("x9_degraded", '[');
    if (b9) {
        if (m.x9_degraded & kX9DegradeSegments) j.str("segments_off");
        if (m.x9_degraded & kX9DegradeGroups) j.str("groups_dropped");
        if (m.x9_degraded & kX9DegradeOverLimit) j.str("over_limit");
    }
    j.close(']');
    // X12: 7-word records (chain first) after the 4-word header
    j.kopen("x12_proxies", '[');
    if (const BuiltModel::ExtBlock* b = block(m, 12u)) {
        for (size_t r = 4u; r + 7u <= b->words.size(); r += 7u) {
            const uint32_t cc = b->words[r];
            if (cc >= m.chain_count) continue;
            j.open('{');
            j.kint("chain", rc_of(cc));
            j.kint("mode", b->words[r + 1u]);
            j.knum("ext_length", f32(b->words[r + 3u]));
            j.knum("radius", f32(b->words[r + 4u]));
            j.kint("flags", b->words[r + 2u]);
            j.kstr("source", cc < m.x12_auto.size() && m.x12_auto[cc] ? "rule" : "preset");
            j.close('}');
        }
    }
    j.close(']');
    j.close('}');
}

}  // namespace

extern "C" {

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_build_report(const MiyuraRigContext* ctx, uint32_t sections, char* buf,
                                                           size_t cap, size_t* out_len) {
    if (!ctx || !out_len) return MIYURA_RIG_ERR_NULL_POINTER;
    if ((sections & ~MIYURA_RIG_REPORT_ALL) != 0u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    RIG_TRY
    const Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (sections == 0u) sections = MIYURA_RIG_REPORT_ALL;
    Json j;
    j.open('{');
    j.kstr("format", "miyura.report/1");
    if (sections & MIYURA_RIG_REPORT_PREFLIGHT) preflight(c, j);
    if (c.built) {  // the other sections describe a build
        if (sections & MIYURA_RIG_REPORT_FIT) fit(c, j);
        if (sections & MIYURA_RIG_REPORT_SOURCES) sources(c, j);
        if (sections & MIYURA_RIG_REPORT_SELECTION) selection(c, j);
        if (sections & MIYURA_RIG_REPORT_WARNINGS) warnings(c, j);
        if (sections & MIYURA_RIG_REPORT_EXTENSIONS) extensions(c, j);
    }
    j.close('}');
    *out_len = j.s.size();
    if (!buf || cap < j.s.size() + 1u) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(buf, j.s.data(), j.s.size());
    buf[j.s.size()] = '\0';
    return MIYURA_RIG_OK;
    RIG_CATCH
}

}  // extern "C"
