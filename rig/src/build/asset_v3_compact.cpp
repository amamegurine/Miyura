// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "build/asset_v3.h"
#include "build/asset_v3_io.h"
#include "build/build.h"
#include "common/rmath.h"
#include "schema/builtin_docs.h"
#include "schema/ext_registry.h"

namespace miyura_rig {

namespace {

constexpr size_t kDigestChars = 16;  // presets and rules: the first 16 hex digits of the SHA-256 of the canonical text
const char* kModeName[3] = {"inherit", "off", "on"};  // MIYURA_RIG_EXT_MODE_*
const char* kB32 = "0123456789abcdefghijklmnopqrstuv";

bool keep_chain(const ChainTopo& t, size_t npresets) {
    return t.preset_index >= 0 && static_cast<size_t>(t.preset_index) < npresets &&
           (t.skip_reason == MIYURA_RIG_SKIP_NONE || t.skip_reason == MIYURA_RIG_SKIP_SHEET_MISMATCH);
}
void put_v3(Out& o, const V3& v) {
    const double d[3] = {v.x, v.y, v.z};
    o.doubles(d, 3);
}
bool all_zero(const std::vector<double>& v) {
    for (double x : v)
        if (x != 0.0) return false;
    return true;
}
bool same_bits(const float* a, const float* b, size_t n) { return std::memcmp(a, b, n * sizeof(float)) == 0; }

// ---------------------------------------------------------------- reader helpers
struct Cr {
    Rd& r;
    Schema& sc;
    explicit Cr(Rd& rd) : r(rd), sc(rd.sc) {}
    const json::Value* opt(const json::Value& o, const char* k) { return o.find(k); }
    bool u32(const json::Value& o, const char* k, uint32_t& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!r.u32(*v, out)) return false;
        sc.pop();
        return true;
    }
    bool i32(const json::Value& o, const char* k, int32_t& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!r.i32(*v, out)) return false;
        sc.pop();
        return true;
    }
    bool u64(const json::Value& o, const char* k, uint64_t& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!r.u64(*v, out)) return false;
        sc.pop();
        return true;
    }
    bool f32(const json::Value& o, const char* k, float& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!r.f32(*v, out)) return false;
        sc.pop();
        return true;
    }
    bool f64(const json::Value& o, const char* k, double& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!r.f64(*v, out)) return false;
        sc.pop();
        return true;
    }
    bool boolean(const json::Value& o, const char* k, bool& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        if (v->type != json::Type::Bool) return sc.fail_key(CODE_TYPE_MISMATCH, k, v);
        out = v->b;
        return true;
    }
    bool str(const json::Value& o, const char* k, std::string& out, size_t cap, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!sc.string(*v, out, cap, false)) return false;
        sc.pop();
        return true;
    }
    bool v3(const json::Value& o, const char* k, V3& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        double d[3];
        if (!r.doubles(*v, d, 3)) return false;
        out = miyura_rig::v3(d[0], d[1], d[2]);
        sc.pop();
        return true;
    }
    bool m4(const json::Value& o, const char* k, M4& out, bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!r.doubles(*v, out.m, 16)) return false;
        sc.pop();
        return true;
    }
    bool dvec(const json::Value& o, const char* k, std::vector<double>& out, size_t n) {
        const json::Value* v = o.find(k);
        if (!v) return true;
        sc.push(k);
        out.assign(n, 0.0);
        if (!r.doubles(*v, out.data(), n)) return false;
        sc.pop();
        return true;
    }
    // Array of bone ids (indices into the recipe's bone list), mapped to target bones.
    bool ids(const json::Value& o, const char* k, const std::vector<uint32_t>& map, std::vector<uint32_t>& out,
             bool required = true) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!sc.array(*v)) return false;
        for (size_t i = 0; i < v->arr.size(); ++i) {
            sc.push_index(i);
            uint32_t id = 0;
            if (!r.u32(v->arr[i], id)) return false;
            if (id >= map.size()) return sc.fail(CODE_BAD_INDEX, &v->arr[i]);
            out.push_back(map[id]);
            sc.pop();
        }
        sc.pop();
        return true;
    }
    bool bone(const json::Value& o, const char* k, const std::vector<uint32_t>& map, int32_t& out, bool required = true) {
        int32_t id = -1;
        if (!i32(o, k, id, required)) return false;
        if (id < -1 || id >= static_cast<int32_t>(map.size())) return sc.fail_key(CODE_BAD_INDEX, k, o.find(k));
        out = id < 0 ? -1 : static_cast<int32_t>(map[static_cast<size_t>(id)]);
        return true;
    }
    template <typename F>
    bool each(const json::Value& o, const char* k, F&& f, bool required = false) {
        const json::Value* v = required ? r.field(o, k) : o.find(k);
        if (!v) return !required;
        sc.push(k);
        if (!sc.array(*v)) return false;
        for (size_t i = 0; i < v->arr.size(); ++i) {
            sc.push_index(i);
            if (!f(v->arr[i], i)) return false;
            sc.pop();
        }
        sc.pop();
        return true;
    }
};

}  // namespace

// ================================================================ writer
bool asset_v3_export_compact(const Context& c, uint32_t flags, std::string& text, Error& err) {
    err = Error();
    if (!c.built || !c.has_chains || !c.has_skel || c.asset_mode) {  // a full asset's model has no recipe
        err.code = CODE_WRONG_STATE;
        err.object_kind = OBJ_MODEL;
        return false;
    }
    const BuiltModel& m = c.model;
    const Skeleton& sk = c.skel;
    const BodyFrame& fr = c.frame;
    const size_t nb = sk.bones.size();
    const size_t np = c.presets.presets.size();

    // ---- chains kept (as the build takes them) and their new indices
    std::vector<int32_t> new_ci(c.chains.size(), -1);
    std::vector<uint32_t> kept;
    for (size_t i = 0; i < c.chains.size(); ++i)
        if (keep_chain(c.chains[i], np)) {
            new_ci[i] = static_cast<int32_t>(kept.size());
            kept.push_back(static_cast<uint32_t>(i));
        }

    // ---- bones the build touches, with their ancestors, in skeleton order
    std::vector<uint8_t> use(nb, 0u);
    auto mark = [&](int64_t b) {
        if (b >= 0 && static_cast<size_t>(b) < nb) use[static_cast<size_t>(b)] = 1u;
    };
    for (uint32_t i : kept) {
        const ChainTopo& t = c.chains[i];
        for (uint32_t b : t.bones) mark(b);
        mark(t.anchor_bone);
        mark(t.tail_bone);
        mark(t.joined_bone);
    }
    for (const Collider& k : c.colliders) {
        mark(k.bone_a);
        mark(k.bone_b);
    }
    for (const NativePrim& p : c.prims) mark(p.bone);
    for (const Context::ColliderOverride& o : c.collider_ov) {
        mark(o.bone_a);
        mark(o.bone_b);
    }
    for (const RefBone& r : c.ref_bones) mark(r.bone);
    for (uint32_t b : c.ov.add_roots) mark(b);
    for (uint32_t b : c.ov.remove_roots) mark(b);
    for (const Overrides::Pre& p : c.ov.preset) mark(p.root);
    for (uint32_t b : c.ov.collision_disabled) mark(b);
    mark(fr.head);
    mark(fr.hips);
    for (size_t b = 0; b < nb; ++b)
        if (use[b])
            for (int32_t p = sk.bones[b].parent; p >= 0 && !use[static_cast<size_t>(p)]; p = sk.bones[static_cast<size_t>(p)].parent)
                use[static_cast<size_t>(p)] = 1u;
    std::vector<int64_t> id(nb, -1);
    std::vector<uint32_t> host;
    for (size_t b = 0; b < nb; ++b)
        if (use[b]) {
            id[b] = static_cast<int64_t>(host.size());
            host.push_back(static_cast<uint32_t>(b));
        }
    auto bid = [&](int64_t b) -> int64_t { return b >= 0 && static_cast<size_t>(b) < nb ? id[static_cast<size_t>(b)] : -1; };

    MiyuraDigestSet dg;
    if (!asset_model_digests(m, dg, err)) return false;
    Out o;
    o.hex = (flags & MIYURA_RIG_ASSET_EXPORT_HEX_F32) != 0u;
    o.s.reserve(1u << 16);
    write_head(o, c, m, dg, true);
    o.key("bone_table");
    o.open('[');
    o.close(']');
    o.key("editor");
    o.open('{');
    o.key("miyura_rig");
    o.open('{');
    o.kv_u("format", 2);
    o.kv_str("form", "compact");
    o.key("world_up");
    put_v3(o, c.up);
    o.key("nominal_frame_dt");
    o.f(c.nominal_frame_dt);
    o.kv_u("build_flags", c.build_flags);
    o.kv_u("discover_flags", c.discover_flags);
    if (sk.tails_repaired) o.kv_u("tails_repaired", 1);

    // ---- bones (authority space)
    o.key("bones");
    o.open('[');
    for (uint32_t h : host) {
        const Bone& b = sk.bones[h];
        o.element();
        o.open('{');
        o.kv_str("name", b.name);
        o.kv_i("parent", bid(b.parent));
        o.key("rest");
        o.floats(b.rest, 16);
        const float t[3] = {b.rest[3], b.rest[7], b.rest[11]};
        if (!same_bits(t, b.head, 3)) {
            o.key("head");
            o.floats(b.head, 3);
        }
        o.key("tail");
        o.floats(b.tail, 3);
        if (b.flags) o.kv_u("flags", b.flags);
        if (b.tail_unknown) o.kv_u("tail_unknown", 1);
        o.close('}');
    }
    o.close(']');

    // ---- body classification the build reads
    o.key("body_frame");
    o.open('{');
    o.kv_u("valid", fr.valid ? 1u : 0u);
    o.kv_u("human", fr.human ? 1u : 0u);
    o.key("up");
    put_v3(o, fr.up);
    o.key("lat");
    put_v3(o, fr.lat);
    o.key("ymin");
    put_f64(o.s, fr.ymin);
    o.key("H");
    put_f64(o.s, fr.H);
    o.kv_i("head", bid(fr.head));
    o.kv_i("hips", bid(fr.hips));
    std::string bits;
    if (fr.zone.size() == nb && fr.core.size() == nb)
        for (uint32_t h : host) bits += kB32[(fr.zone[h] & 15u) | (fr.core[h] ? 16u : 0u)];
    o.kv_str("bits", bits);  // per bone: zone | core << 4, base 32 ("" = no classification)
    o.close('}');

    // ---- chains
    o.key("chains");
    o.open('[');
    for (uint32_t i : kept) {
        const ChainTopo& t = c.chains[i];
        o.element();
        o.open('{');
        o.key("bones");
        o.open('[');
        for (uint32_t b : t.bones) {
            o.element();
            o.i(bid(b));
        }
        o.close(']');
        o.kv_i("anchor", bid(t.anchor_bone));
        if (t.tail_bone >= 0) o.kv_i("tail_bone", bid(t.tail_bone));
        if (t.joined_bone >= 0) o.kv_i("skin_next", bid(t.joined_bone));
        if (t.trimmed_bones) o.kv_u("trimmed", t.trimmed_bones);
        if (t.anchor_zone) o.kv_u("anchor_zone", t.anchor_zone);
        const uint32_t fl = t.flags & ~MIYURA_RIG_CHAIN_FLAG_IN_SHEET;
        if (fl) o.kv_u("flags", fl);
        o.kv_u("tail_node", t.tail_node ? 1u : 0u);
        o.kv_u("node_count", t.node_count);
        o.kv_i("preset", t.preset_index);
        if (t.rule_index >= 0) o.kv_i("rule", t.rule_index);
        if (!t.collision_enabled) o.kv_u("collision", 0);
        if (t.user_preset) o.kv_u("user_preset", 1);
        o.key("length");
        put_f64(o.s, t.total_length);
        if (t.pmx_allow != 0xFFFFu) o.kv_u("pmx_allow", t.pmx_allow);
        if (!t.node_radius_override.empty()) {
            o.key("radius_override");
            o.doubles(t.node_radius_override.data(), t.node_radius_override.size());
        }
        if (!t.skin_radius.empty() && !all_zero(t.skin_radius)) {
            o.key("skin_radius");
            o.doubles(t.skin_radius.data(), t.skin_radius.size());
        }
        o.close('}');
    }
    o.close(']');

    // ---- colliders before host overrides (fitted / asset), native primitives, overrides
    o.key("colliders");
    o.open('[');
    for (const Collider& k : c.colliders) {
        o.element();
        o.open('{');
        o.kv_i("bone_a", bid(k.bone_a));
        o.kv_i("bone_b", bid(k.bone_b));
        o.key("a");
        put_v3(o, k.a);
        o.key("b");
        put_v3(o, k.b);
        o.key("fit");
        put_f64(o.s, k.fit_radius);
        o.key("margin");
        put_f64(o.s, k.margin);
        o.key("eff");
        put_f64(o.s, k.effective);
        o.kv_u("zone", k.zone);
        o.kv_u("source", k.source);
        o.kv_u("core_flags", k.core_flags);
        if (k.overridden) o.kv_u("overridden", 1);
        if (k.kind != Collider::kAutoKind) {
            o.kv_u("kind", k.kind);
            o.kv_u("prim_id", k.prim_id);
            o.key("frame");
            o.doubles(k.frame.m, 16);
            o.key("p0");
            put_v3(o, k.p0);
            o.key("p1");
            put_v3(o, k.p1);
            o.key("radii");
            put_v3(o, k.radii);
        }
        if (k.friction != 0.2f || k.barrier_w != 0.0f || k.barrier_k != 0.0f || k.one_sided != 0.0f) {
            o.key("surface");
            const float s4[4] = {k.friction, k.barrier_w, k.barrier_k, k.one_sided};
            o.floats(s4, 4);
        }
        o.close('}');
    }
    o.close(']');
    if (!c.prims.empty()) {
        o.key("prims");
        o.open('[');
        for (const NativePrim& p : c.prims) {
            o.element();
            o.open('{');
            o.kv_u("id", p.id);
            o.kv_u("kind", p.kind);
            o.kv_u("source", p.source);
            o.kv_u("layer_mask", p.layer_mask);
            o.kv_i("bone", bid(p.bone));
            if (p.leg) o.kv_u("leg", 1);
            o.key("local");
            o.doubles(p.local.m, 16);
            o.key("p0");
            put_v3(o, p.p0);
            o.key("p1");
            put_v3(o, p.p1);
            o.key("radii");
            put_v3(o, p.radii);
            o.key("surface");
            const float s4[4] = {p.friction, p.barrier_w, p.barrier_k, p.one_sided};
            o.floats(s4, 4);
            o.close('}');
        }
        o.close(']');
    }
    if (!c.collider_ov.empty()) {
        o.key("collider_overrides");
        o.open('[');
        for (const Context::ColliderOverride& v : c.collider_ov) {
            o.element();
            o.open('{');
            o.kv_i("bone_a", bid(v.bone_a));
            o.kv_i("bone_b", bid(v.bone_b));
            o.kv_u("zone", v.zone);
            o.kv_u("flags", v.flags);
            o.key("radius");
            put_f64(o.s, v.radius);
            o.key("margin");
            put_f64(o.s, v.margin);
            o.close('}');
        }
        o.close(']');
    }

    // ---- per-chain settings kept by root name, X2 declarations and PMX joint links
    if (!c.chain_filters.empty()) {
        o.key("chain_filters");
        o.open('[');
        for (const ChainFilter& f : c.chain_filters) {
            o.element();
            o.open('{');
            o.kv_str("root", f.root);
            o.kv_u("flags", f.flags);
            o.kv_u("layer_mask", f.layer_mask);
            o.kv_u("exclude", f.exclude);
            o.close('}');
        }
        o.close(']');
    }
    if (!c.ref_bones.empty()) {
        o.key("ref_bones");
        o.open('[');
        for (const RefBone& r : c.ref_bones) {
            o.element();
            o.open('{');
            o.kv_str("root", r.root);
            o.kv_i("bone", bid(r.bone));
            o.close('}');
        }
        o.close(']');
    }
    if (!c.x2_decl.empty()) {
        o.key("x2_links");
        o.open('[');
        for (const X2Decl& d : c.x2_decl) {
            o.element();
            o.open('{');
            o.kv_str("a", d.root_a);
            o.kv_str("b", d.root_b);
            o.kv_u("first", d.first);
            o.kv_u("n", d.n);
            o.key("k");
            o.f(d.k);
            o.key("rho");
            o.f(d.rho);
            o.close('}');
        }
        o.close(']');
    }
    const bool pmx = c.phys.active || c.fixed_pmx_layers;
    if (pmx) {
        o.kv_u("pmx_layers", 1);
        o.key("joint_links");
        o.open('[');
        for (const X2Link& l : m.x2_joint_links) {
            if (l.a >= new_ci.size() || l.b >= new_ci.size() || new_ci[l.a] < 0 || new_ci[l.b] < 0) continue;
            o.element();
            o.open('{');
            o.kv_i("a", new_ci[l.a]);
            o.kv_i("b", new_ci[l.b]);
            o.kv_u("first", l.first);
            o.kv_u("n", l.n);
            o.key("k");
            o.f(l.k);
            o.key("rho");
            o.f(l.rho);
            o.close('}');
        }
        o.close(']');
    }

    // ---- discovery overrides (edit state)
    if (!c.ov.add_roots.empty() || !c.ov.remove_roots.empty() || !c.ov.preset.empty() || !c.ov.collision_disabled.empty() ||
        c.ov.only_declared) {
        o.key("overrides");
        o.open('{');
        auto list = [&](const char* k, const std::vector<uint32_t>& v) {
            o.key(k);
            o.open('[');
            for (uint32_t b : v) {
                o.element();
                o.i(bid(b));
            }
            o.close(']');
        };
        list("add", c.ov.add_roots);
        list("remove", c.ov.remove_roots);
        o.key("presets");
        o.open('[');
        for (const Overrides::Pre& p : c.ov.preset) {
            o.element();
            o.open('[');
            o.sep();
            o.i(bid(p.root));
            o.sep();
            o.i(p.preset);
            o.close(']');
        }
        o.close(']');
        list("no_collision", c.ov.collision_disabled);
        if (c.ov.only_declared) o.kv_u("only_declared", 1);
        o.close('}');
    }

    // ---- extension settings: mode, the rule version this recipe was configured with, instance fields set
    o.key("extensions");
    o.open('[');
    for (uint32_t e = 0; e < kRigExtCount; ++e) {
        const ExtDef& d = ext_def(e);
        o.element();
        o.open('{');
        o.kv_u("id", d.id);
        o.kv_str("mode", kModeName[c.ext.mode[e] <= 2u ? c.ext.mode[e] : 0u]);
        o.kv_u("rule_version", d.rule_version);
        if (c.ext.inst_set[e]) {
            o.key("inst");
            o.open('[');
            for (uint32_t f = 0; f < kMaxExtFields; ++f)
                if (c.ext.inst_set[e] & (1u << f)) {
                    o.element();
                    o.open('[');
                    o.sep();
                    o.u(f);
                    o.sep();
                    o.u(c.ext.inst_val[e][f]);
                    o.close(']');
                }
            o.close(']');
        }
        o.close('}');
    }
    o.close(']');

    // ---- presets in context order (built-in unchanged: name and digest; others embedded) and naming rules
    const PresetSet& builtin = builtin_presets();
    o.key("presets");
    o.open('[');
    for (const Preset& p : c.presets.presets) {
        const std::string dgst = preset_digest(p).substr(0, kDigestChars);
        const int32_t bi = builtin.find(p.name);
        const bool is_builtin = bi >= 0 && builtin.presets[static_cast<size_t>(bi)].canon == p.canon;
        o.element();
        o.open('{');
        o.kv_str("name", p.name);
        o.kv_str("digest", dgst);
        if (!is_builtin) {
            o.key("preset");
            o.s += p.canon;
        }
        o.close('}');
    }
    o.close(']');
    if (c.has_rules) {
        o.key("rules");
        o.open('{');
        o.kv_str("digest", rules_digest(c.rules).substr(0, kDigestChars));
        if (c.rules.canon != builtin_rules().canon) {
            o.key("rules");
            o.s += c.rules.canon;
        }
        o.close('}');
    }
    o.close('}');
    o.close('}');
    o.close('}');
    o.s += '\n';
    text = std::move(o.s);
    return true;
}

// ================================================================ reader
bool asset_v3_load_compact(Context& c, const json::Value& doc, Rd& r, AssetState& st,
                           const std::vector<BuiltModel::ExtBlock>& want_ext, const std::string want_digest[3],
                           uint32_t info_flags, const MiyuraRigAssetImportOptions& opt, Error& err) {
    Schema& sc = r.sc;
    Cr q(r);
    if (const json::Value* u = doc.find("user_data")) {
        sc.push("user_data");
        if (!sc.object(*u)) return false;
        sc.pop();
        info_flags |= MIYURA_RIG_ASSET_INFO_DROPPED_FREE_DATA;
    }
    const json::Value* ed = doc.find("editor");
    if (!ed) {
        err.code = CODE_ASSET_NO_BINDING;
        err.path = "/editor";
        return false;
    }
    sc.push("editor");
    if (!sc.object(*ed)) return false;
    for (const std::string& k : ed->keys)
        if (k != "miyura_rig") info_flags |= MIYURA_RIG_ASSET_INFO_DROPPED_FREE_DATA;
    const json::Value* bd = ed->find("miyura_rig");
    if (!bd) return sc.fail_key(CODE_ASSET_NO_BINDING, "miyura_rig", ed);
    sc.push("miyura_rig");
    if (!sc.object(*bd)) return false;
    {
        uint32_t fmt = 0;
        const json::Value* v = bd->find("format");
        if (!v) return sc.fail(CODE_ASSET_NO_BINDING, bd);
        if (!q.u32(*bd, "format", fmt)) return false;
        if (fmt != 2u) return sc.fail_key(CODE_ASSET_NO_BINDING, "format", v);
    }
    if (!r.keys(*bd, nullptr, {"format", "form", "world_up", "nominal_frame_dt", "build_flags", "discover_flags",
                               "tails_repaired", "bones", "body_frame", "chains", "colliders", "prims",
                               "collider_overrides", "chain_filters", "ref_bones", "x2_links", "pmx_layers",
                               "joint_links", "overrides", "extensions", "presets", "rules"}))
        return false;
    if (!want_string(r, *bd, "form", "compact")) return false;

    Context n;  // built aside; committed to c only when everything matched
    n.conv = c.conv;
    n.has_conv = true;

    // ---- bones: bound to the host skeleton by name, or a skeleton of their own
    std::vector<uint32_t> map;  // recipe bone id -> target bone
    {
        std::vector<Bone> bones;
        if (!q.each(*bd, "bones", [&](const json::Value& e, size_t i) {
                if (!sc.object(e) || !r.keys(e, nullptr, {"name", "parent", "rest", "head", "tail", "flags", "tail_unknown"}))
                    return false;
                Bone b;
                if (!q.str(e, "name", b.name, MIYURA_RIG_MAX_NAME_BYTES)) return false;
                if (b.name.empty()) return sc.fail_key(CODE_EMPTY_VALUE, "name", &e);
                if (!q.i32(e, "parent", b.parent)) return false;
                if (b.parent < -1 || b.parent == static_cast<int32_t>(i)) return sc.fail_key(CODE_BAD_INDEX, "parent", e.find("parent"));
                const json::Value* x = r.field(e, "rest");
                if (!x) return false;
                sc.push("rest");
                if (!r.floats(*x, b.rest, 16)) return false;
                sc.pop();
                b.head[0] = b.rest[3];
                b.head[1] = b.rest[7];
                b.head[2] = b.rest[11];
                if ((x = e.find("head")) != nullptr) {
                    sc.push("head");
                    if (!r.floats(*x, b.head, 3)) return false;
                    sc.pop();
                }
                if (!(x = r.field(e, "tail"))) return false;
                sc.push("tail");
                if (!r.floats(*x, b.tail, 3)) return false;
                sc.pop();
                if (!q.u32(e, "flags", b.flags, false)) return false;
                uint32_t tu = 0;
                if (!q.u32(e, "tail_unknown", tu, false)) return false;
                b.tail_unknown = tu ? 1u : 0u;
                bones.push_back(std::move(b));
                return true;
            }, true))
            return false;
        uint32_t repaired = 0;
        if (!q.u32(*bd, "tails_repaired", repaired, false)) return false;
        for (size_t i = 0; i < bones.size(); ++i)
            if (bones[i].parent >= static_cast<int32_t>(bones.size())) {
                sc.push("bones");
                sc.push_index(i);
                return sc.fail_key(CODE_BAD_INDEX, "parent");
            }
        if (c.has_skel) {
            n.skel = c.skel;
            n.skin = c.skin;
            double max_dev = 0.0;
            uint32_t warn = 0;
            std::vector<std::string> names;
            for (const Bone& k : bones) names.push_back(k.name);
            BoneBinding bind;
            if (const uint32_t code = bind_asset_bones(c.skel, names, bind)) {
                err.bone_name = names[bind.failed];
                if (bind.host_bone >= 0) err.bone_index = bind.host_bone;
                sc.push("bones");
                sc.push_index(bind.failed);
                return sc.fail(code);
            }
            map = std::move(bind.host);
            st.info.reserved[2] = bind.by_key;
            std::vector<uint8_t> bound(c.skel.bones.size(), 0u);
            for (uint32_t b : map) bound[b] = 1u;
            for (size_t i = 0; i < bones.size(); ++i) {
                const int32_t found = static_cast<int32_t>(map[i]);
                const Bone& h = c.skel.bones[map[i]];
                // the recipe's parent is the host parent (the bone list keeps every ancestor); a recipe root may sit
                // below host bones the recipe does not list (UE turns the FBX armature node into a root bone)
                const bool ok_parent = bones[i].parent < 0
                                           ? (h.parent < 0 || bound[static_cast<size_t>(h.parent)] == 0u)
                                           : h.parent == static_cast<int32_t>(map[static_cast<size_t>(bones[i].parent)]);
                if (!ok_parent) {
                    err.bone_name = h.name;
                    err.bone_index = found;
                    sc.push("bones");
                    sc.push_index(i);
                    return sc.fail_key(CODE_ASSET_TOPOLOGY_MISMATCH, "parent");
                }
                const double dev = asset_rest_deviation_frame(h, bones[i].rest, bones[i].tail);
                max_dev = std::max(max_dev, dev);
                if (dev >= static_cast<double>(opt.rest_warn_m)) ++warn;
                if (dev >= static_cast<double>(opt.rest_fail_m) && (opt.flags & MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH) == 0u) {
                    err = Error();
                    err.code = CODE_ASSET_REST_MISMATCH;
                    err.path = "/editor/miyura_rig/bones/" + std::to_string(i);
                    err.bone_name = h.name;
                    err.bone_index = found;
                    err.object_kind = OBJ_BONE;
                    return false;
                }
            }
            st.info.rest_warn_count = warn;
            st.info.rest_max_dev_m = static_cast<float>(max_dev);
            // The rebuild runs on the recipe's bone names and geometry: the host skeleton binds by name (bone order, the
            // bones the recipe does not list) and must match in heads and frames, but a host without bone tails (UE derives them
            // from the first child) or with other tails or flags rebuilds the same model as the authoring host.
            for (size_t i = 0; i < bones.size(); ++i) {
                Bone& h = n.skel.bones[map[i]];
                h.name = bones[i].name;  // the rebuild sees the asset's names, also where the key bound another spelling
                std::memcpy(h.rest, bones[i].rest, sizeof h.rest);
                std::memcpy(h.head, bones[i].head, sizeof h.head);
                std::memcpy(h.tail, bones[i].tail, sizeof h.tail);
                h.flags = bones[i].flags;
                h.tail_unknown = bones[i].tail_unknown;
                const double d[3] = {static_cast<double>(h.tail[0]) - h.head[0], static_cast<double>(h.tail[1]) - h.head[1],
                                     static_cast<double>(h.tail[2]) - h.head[2]};
                h.length = sqrt_d(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));  // as skeleton_from_bones
            }
            n.skel.tails_repaired = repaired;
        } else {
            for (size_t i = 0; i < bones.size(); ++i) map.push_back(static_cast<uint32_t>(i));
            Error e;
            if (!skeleton_from_bones(std::move(bones), n.skel, e)) {
                err = e;
                err.path = "/editor/miyura_rig/bones";
                return false;
            }
            n.skel.tails_repaired = repaired;
        }
        n.has_skel = true;
    }
    const size_t nb = n.skel.bones.size();

    // ---- world up, frame interval, flags
    if (!q.v3(*bd, "world_up", n.up)) return false;
    n.has_up = true;
    if (!q.f32(*bd, "nominal_frame_dt", n.nominal_frame_dt)) return false;
    if (!(n.nominal_frame_dt > 0.0f) || n.nominal_frame_dt > 1.0f) return sc.fail_key(CODE_OUT_OF_RANGE, "nominal_frame_dt");
    if (!q.u32(*bd, "build_flags", n.build_flags)) return false;
    if (!q.u32(*bd, "discover_flags", n.discover_flags)) return false;

    // ---- body classification
    {
        const json::Value* f = r.field(*bd, "body_frame");
        if (!f) return false;
        sc.push("body_frame");
        if (!sc.object(*f) || !r.keys(*f, nullptr, {"valid", "human", "up", "lat", "ymin", "H", "head", "hips", "bits"}))
            return false;
        BodyFrame& fr = n.frame;
        uint32_t valid = 0, human = 0;
        if (!q.u32(*f, "valid", valid) || !q.u32(*f, "human", human)) return false;
        fr.valid = valid != 0u;
        fr.human = human != 0u;
        if (!q.v3(*f, "up", fr.up) || !q.v3(*f, "lat", fr.lat) || !q.f64(*f, "ymin", fr.ymin) || !q.f64(*f, "H", fr.H))
            return false;
        if (!q.bone(*f, "head", map, fr.head) || !q.bone(*f, "hips", map, fr.hips)) return false;
        std::string bits;
        if (!q.str(*f, "bits", bits, size_t(1) << 22)) return false;
        if (!bits.empty()) {
            if (bits.size() != map.size()) return sc.fail_key(CODE_OUT_OF_RANGE, "bits");
            fr.zone.assign(nb, 0u);
            fr.core.assign(nb, 0u);
            fr.structural.assign(nb, 0u);
            fr.excluded.assign(nb, 0u);
            for (size_t i = 0; i < bits.size(); ++i) {
                const char* p = std::strchr(kB32, bits[i]);
                if (!p || bits[i] == '\0') return sc.fail_key(CODE_BAD_PATTERN, "bits");
                const uint32_t v = static_cast<uint32_t>(p - kB32);
                fr.zone[map[i]] = static_cast<uint8_t>(v & 15u);
                fr.core[map[i]] = static_cast<uint8_t>(v >> 4);
            }
        }
        sc.pop();
        n.classified = true;
    }

    // ---- presets (in the recorded order) and naming rules
    {
        const PresetSet& builtin = builtin_presets();
        bool changed = false;
        if (!q.each(*bd, "presets", [&](const json::Value& e, size_t) {
                if (!sc.object(e) || !r.keys(e, nullptr, {"name", "digest", "preset"})) return false;
                std::string name, dgst;
                if (!q.str(e, "name", name, 255) || !q.str(e, "digest", dgst, 64)) return false;
                if (dgst.size() != kDigestChars || !lower_hex(dgst)) return sc.fail_key(CODE_BAD_PATTERN, "digest", e.find("digest"));
                Preset p;
                if (const json::Value* pv = e.find("preset")) {
                    json::Value wrap;  // {"schema_version": 2, "presets": [<embedded>]}
                    wrap.type = json::Type::Object;
                    json::Value ver;
                    ver.type = json::Type::Number;
                    ver.integral = ver.mag_fits = true;
                    ver.mag = 2;
                    ver.f = 2.0f;
                    json::Value arr;
                    arr.type = json::Type::Array;
                    arr.arr.push_back(*pv);
                    wrap.keys = {"schema_version", "presets"};
                    wrap.vals = {ver, arr};
                    PresetSet one;
                    Error pe;
                    if (!load_preset_set(wrap, one, pe)) {
                        err = pe;
                        sc.push("preset");
                        return sc.fail(pe.code == CODE_NONE ? CODE_TYPE_MISMATCH : pe.code, pv);
                    }
                    p = std::move(one.presets[0]);
                    if (p.name != name) return sc.fail_key(CODE_BAD_ENUM, "name", e.find("name"));
                    if (preset_digest(p).substr(0, kDigestChars) != dgst)
                        return sc.fail_key(CODE_ASSET_DIGEST_MISMATCH, "digest", e.find("digest"));
                } else {
                    const int32_t bi = builtin.find(name);
                    if (bi < 0) return sc.fail_key(CODE_NOT_FOUND, "name", e.find("name"));
                    p = builtin.presets[static_cast<size_t>(bi)];
                    // the built-in preset of this library differs from the one the asset was made with
                    if (preset_digest(p).substr(0, kDigestChars) != dgst)
                        return sc.fail_key(CODE_ASSET_DIGEST_MISMATCH, "digest", e.find("digest"));
                }
                if (n.presets.find(name) >= 0) return sc.fail_key(CODE_DUPLICATE_NAME, "name", e.find("name"));
                if (c.has_presets) {
                    const int32_t li = c.presets.find(name);
                    if (li >= 0 && c.presets.presets[static_cast<size_t>(li)].canon != p.canon) changed = true;
                }
                n.presets.presets.push_back(std::move(p));
                return true;
            }, true))
            return false;
        n.has_presets = true;
        if (changed) info_flags |= MIYURA_RIG_ASSET_INFO_LIBRARY_CHANGED;
        if (const json::Value* rv = bd->find("rules")) {
            sc.push("rules");
            if (!sc.object(*rv) || !r.keys(*rv, nullptr, {"digest", "rules"})) return false;
            std::string dgst;
            if (!q.str(*rv, "digest", dgst, 64)) return false;
            if (dgst.size() != kDigestChars || !lower_hex(dgst)) return sc.fail_key(CODE_BAD_PATTERN, "digest");
            if (const json::Value* doc_r = rv->find("rules")) {
                Error re;
                if (!load_rule_set(*doc_r, n.rules, re)) {
                    err = re;
                    sc.push("rules");
                    return sc.fail(re.code == CODE_NONE ? CODE_TYPE_MISMATCH : re.code, doc_r);
                }
            } else {
                n.rules = builtin_rules();
            }
            if (rules_digest(n.rules).substr(0, kDigestChars) != dgst) return sc.fail_key(CODE_ASSET_DIGEST_MISMATCH, "digest");
            n.has_rules = true;
            sc.pop();
        }
    }
    const int32_t np = static_cast<int32_t>(n.presets.presets.size());

    // ---- extension settings. Newer automatic rules than this library's are refused; older ones are rebuilt with today's rules,
    // and `old_rules` (the first of them) is what a different result is reported as
    std::string old_rules;
    if (!q.each(*bd, "extensions", [&](const json::Value& e, size_t i) {
            if (!sc.object(e) || !r.keys(e, nullptr, {"id", "mode", "rule_version", "inst"})) return false;
            uint32_t eid = 0, rv = 0;
            if (!q.u32(e, "id", eid) || !q.u32(e, "rule_version", rv)) return false;
            const int32_t reg = ext_index_of_id(eid);
            if (reg < 0) return sc.fail_key(CODE_UNSUPPORTED_SCHEMA_VERSION, "id", e.find("id"));
            const uint32_t have = ext_def(static_cast<uint32_t>(reg)).rule_version;
            if (rv > have) return sc.fail_key(CODE_ASSET_RULE_VERSION, "rule_version", e.find("rule_version"));
            if (rv < have && old_rules.empty()) old_rules = "/editor/miyura_rig/extensions/" + std::to_string(i) + "/rule_version";
            std::string mode;
            if (!q.str(e, "mode", mode, 16)) return false;
            uint32_t mv = 3u;
            for (uint32_t k = 0; k < 3; ++k)
                if (mode == kModeName[k]) mv = k;
            if (mv > 2u) return sc.fail_key(CODE_BAD_ENUM, "mode", e.find("mode"));
            n.ext.mode[reg] = mv;
            return q.each(e, "inst", [&](const json::Value& pr, size_t) {
                if (!sc.array(pr) || pr.arr.size() != 2u) return sc.fail(CODE_TYPE_MISMATCH, &pr);
                uint32_t f = 0, w = 0;
                if (!r.u32(pr.arr[0], f) || !r.u32(pr.arr[1], w)) return false;
                if (f >= kMaxExtFields) return sc.fail(CODE_BAD_INDEX, &pr);
                n.ext.inst_set[reg] |= 1u << f;
                n.ext.inst_val[reg][f] = w;
                return true;
            });
        }, true))
        return false;

    // ---- chains
    if (!q.each(*bd, "chains", [&](const json::Value& e, size_t) {
            if (!sc.object(e) ||
                !r.keys(e, nullptr, {"bones", "anchor", "tail_bone", "trimmed", "anchor_zone", "flags", "tail_node", "node_count",
                                     "preset", "rule", "collision", "user_preset", "length", "pmx_allow", "radius_override",
                                     "skin_radius", "skin_next"}))
                return false;
            ChainTopo t;
            if (!q.ids(e, "bones", map, t.bones)) return false;
            if (t.bones.empty()) return sc.fail_key(CODE_BAD_NODE_COUNT, "bones", e.find("bones"));
            if (!q.bone(e, "anchor", map, t.anchor_bone) || !q.bone(e, "tail_bone", map, t.tail_bone, false) ||
                !q.bone(e, "skin_next", map, t.joined_bone, false))
                return false;
            uint32_t tn = 0, col = 1, up = 0;
            if (!q.u32(e, "trimmed", t.trimmed_bones, false) || !q.u32(e, "anchor_zone", t.anchor_zone, false) ||
                !q.u32(e, "flags", t.flags, false) || !q.u32(e, "tail_node", tn) || !q.u32(e, "node_count", t.node_count) ||
                !q.i32(e, "preset", t.preset_index) || !q.i32(e, "rule", t.rule_index, false) ||
                !q.u32(e, "collision", col, false) || !q.u32(e, "user_preset", up, false) ||
                !q.f64(e, "length", t.total_length) || !q.u32(e, "pmx_allow", t.pmx_allow, false))
                return false;
            t.tail_node = tn != 0u;
            t.collision_enabled = col != 0u;
            t.user_preset = up != 0u;
            if (t.preset_index < 0 || t.preset_index >= np) return sc.fail_key(CODE_BAD_INDEX, "preset", e.find("preset"));
            if (t.node_count != t.bones.size() + (t.tail_node ? 1u : 0u) || t.node_count < 2u)
                return sc.fail_key(CODE_BAD_NODE_COUNT, "node_count", e.find("node_count"));
            if (!q.dvec(e, "radius_override", t.node_radius_override, t.node_count) ||
                !q.dvec(e, "skin_radius", t.skin_radius, t.node_count))
                return false;
            if (t.skin_radius.empty()) t.skin_radius.assign(t.node_count, 0.0);
            t.skin_radius_fixed = true;
            t.joined_fixed = true;  // a recipe without skin_next: not joined, so its flared rings stay chains
            n.chains.push_back(std::move(t));
            return true;
        }, true))
        return false;
    n.has_chains = true;
    const uint32_t nc = static_cast<uint32_t>(n.chains.size());

    // ---- colliders, native primitives, host overrides
    if (!q.each(*bd, "colliders", [&](const json::Value& e, size_t) {
            if (!sc.object(e) ||
                !r.keys(e, nullptr, {"bone_a", "bone_b", "a", "b", "fit", "margin", "eff", "zone", "source", "core_flags",
                                     "overridden", "kind", "prim_id", "frame", "p0", "p1", "radii", "surface"}))
                return false;
            Collider k;
            uint32_t ov = 0;
            if (!q.bone(e, "bone_a", map, k.bone_a) || !q.bone(e, "bone_b", map, k.bone_b) || !q.v3(e, "a", k.a) ||
                !q.v3(e, "b", k.b) || !q.f64(e, "fit", k.fit_radius) || !q.f64(e, "margin", k.margin) ||
                !q.f64(e, "eff", k.effective) || !q.u32(e, "zone", k.zone) || !q.u32(e, "source", k.source) ||
                !q.u32(e, "core_flags", k.core_flags) || !q.u32(e, "overridden", ov, false) ||
                !q.u32(e, "kind", k.kind, false) || !q.u32(e, "prim_id", k.prim_id, false) || !q.m4(e, "frame", k.frame, false) ||
                !q.v3(e, "p0", k.p0, false) || !q.v3(e, "p1", k.p1, false) || !q.v3(e, "radii", k.radii, false))
                return false;
            if (k.bone_a < 0) return sc.fail_key(CODE_BAD_INDEX, "bone_a", e.find("bone_a"));
            k.overridden = ov != 0u;
            if (const json::Value* s4 = e.find("surface")) {
                float s[4];
                sc.push("surface");
                if (!r.floats(*s4, s, 4)) return false;
                sc.pop();
                k.friction = s[0];
                k.barrier_w = s[1];
                k.barrier_k = s[2];
                k.one_sided = s[3];
            }
            n.colliders.push_back(k);
            return true;
        }, true))
        return false;
    if (n.colliders.size() > MIYURA_MAX_COLLIDERS) return sc.fail_key(CODE_LIMIT_EXCEEDED, "colliders");
    if (!q.each(*bd, "prims", [&](const json::Value& e, size_t) {
            if (!sc.object(e) ||
                !r.keys(e, nullptr, {"id", "kind", "source", "layer_mask", "bone", "leg", "local", "p0", "p1", "radii", "surface"}))
                return false;
            NativePrim p;
            float s[4];
            uint32_t leg = 0;
            if (!q.u32(e, "id", p.id) || !q.u32(e, "kind", p.kind) || !q.u32(e, "source", p.source) ||
                !q.u32(e, "layer_mask", p.layer_mask) || !q.bone(e, "bone", map, p.bone) || !q.m4(e, "local", p.local) ||
                !q.v3(e, "p0", p.p0) || !q.v3(e, "p1", p.p1) || !q.v3(e, "radii", p.radii) || !q.u32(e, "leg", leg, false))
                return false;
            p.leg = leg != 0u;
            const json::Value* s4 = r.field(e, "surface");
            if (!s4) return false;
            sc.push("surface");
            if (!r.floats(*s4, s, 4)) return false;
            sc.pop();
            p.friction = s[0];
            p.barrier_w = s[1];
            p.barrier_k = s[2];
            p.one_sided = s[3];
            if (p.id == 0u) return sc.fail_key(CODE_BAD_INDEX, "id", e.find("id"));
            n.next_prim_id = std::max(n.next_prim_id, p.id + 1u);
            n.prims.push_back(p);
            return true;
        }))
        return false;
    if (!q.each(*bd, "collider_overrides", [&](const json::Value& e, size_t) {
            if (!sc.object(e) || !r.keys(e, nullptr, {"bone_a", "bone_b", "zone", "flags", "radius", "margin"})) return false;
            Context::ColliderOverride v;
            if (!q.bone(e, "bone_a", map, v.bone_a) || !q.bone(e, "bone_b", map, v.bone_b) || !q.u32(e, "zone", v.zone) ||
                !q.u32(e, "flags", v.flags) || !q.f64(e, "radius", v.radius) || !q.f64(e, "margin", v.margin))
                return false;
            n.collider_ov.push_back(v);
            return true;
        }))
        return false;

    // ---- chain filters, reference bones, X2 declarations, PMX joint links
    if (!q.each(*bd, "chain_filters", [&](const json::Value& e, size_t) {
            if (!sc.object(e) || !r.keys(e, nullptr, {"root", "flags", "layer_mask", "exclude"})) return false;
            ChainFilter f;
            if (!q.str(e, "root", f.root, MIYURA_RIG_MAX_NAME_BYTES) || !q.u32(e, "flags", f.flags) ||
                !q.u32(e, "layer_mask", f.layer_mask) || !q.u64(e, "exclude", f.exclude))
                return false;
            n.chain_filters.push_back(std::move(f));
            return true;
        }))
        return false;
    if (!q.each(*bd, "ref_bones", [&](const json::Value& e, size_t) {
            if (!sc.object(e) || !r.keys(e, nullptr, {"root", "bone"})) return false;
            RefBone rb;
            if (!q.str(e, "root", rb.root, MIYURA_RIG_MAX_NAME_BYTES) || !q.bone(e, "bone", map, rb.bone)) return false;
            n.ref_bones.push_back(std::move(rb));
            return true;
        }))
        return false;
    if (!q.each(*bd, "x2_links", [&](const json::Value& e, size_t) {
            if (!sc.object(e) || !r.keys(e, nullptr, {"a", "b", "first", "n", "k", "rho"})) return false;
            X2Decl d;
            if (!q.str(e, "a", d.root_a, MIYURA_RIG_MAX_NAME_BYTES) || !q.str(e, "b", d.root_b, MIYURA_RIG_MAX_NAME_BYTES) ||
                !q.u32(e, "first", d.first) || !q.u32(e, "n", d.n) || !q.f32(e, "k", d.k) || !q.f32(e, "rho", d.rho))
                return false;
            n.x2_decl.push_back(std::move(d));
            return true;
        }))
        return false;
    {
        uint32_t pmx = 0;
        if (!q.u32(*bd, "pmx_layers", pmx, false)) return false;
        n.fixed_pmx_layers = pmx != 0u;
        n.fixed_joints = n.fixed_pmx_layers;
        if (!q.each(*bd, "joint_links", [&](const json::Value& e, size_t) {
                if (!sc.object(e) || !r.keys(e, nullptr, {"a", "b", "first", "n", "k", "rho"})) return false;
                X2Link l;
                if (!q.u32(e, "a", l.a) || !q.u32(e, "b", l.b) || !q.u32(e, "first", l.first) || !q.u32(e, "n", l.n) ||
                    !q.f32(e, "k", l.k) || !q.f32(e, "rho", l.rho))
                    return false;
                if (l.a >= nc || l.b >= nc) return sc.fail(CODE_BAD_INDEX, &e);
                n.fixed_joint_links.push_back(l);
                return true;
            }))
            return false;
    }

    // ---- discovery overrides (edit state)
    if (const json::Value* ov = bd->find("overrides")) {
        sc.push("overrides");
        if (!sc.object(*ov) || !r.keys(*ov, nullptr, {"add", "remove", "presets", "no_collision", "only_declared"}))
            return false;
        uint32_t od = 0;
        if (!q.ids(*ov, "add", map, n.ov.add_roots, false) || !q.ids(*ov, "remove", map, n.ov.remove_roots, false) ||
            !q.ids(*ov, "no_collision", map, n.ov.collision_disabled, false) || !q.u32(*ov, "only_declared", od, false))
            return false;
        n.ov.only_declared = od != 0u;
        if (!q.each(*ov, "presets", [&](const json::Value& pr, size_t) {
                if (!sc.array(pr) || pr.arr.size() != 2u) return sc.fail(CODE_TYPE_MISMATCH, &pr);
                uint32_t b = 0;
                int32_t p = 0;
                if (!r.u32(pr.arr[0], b) || !r.i32(pr.arr[1], p)) return false;
                if (b >= map.size() || p < -1 || p >= np) return sc.fail(CODE_BAD_INDEX, &pr);
                n.ov.preset.push_back({map[b], p});
                return true;
            }))
            return false;
        sc.pop();
    }
    sc.pop();
    sc.pop();

    // ---- the same build, then the digests and the extension set must match metadata
    n.fixed_colliders = true;
    Error be;
    if (!context_build(n, n.build_flags, be)) {
        err = be;
        if (err.path.empty()) err.path = "/editor/miyura_rig";
        return false;
    }
    auto differs = [&](const std::string& path) {
        err = Error();
        err.code = old_rules.empty() ? CODE_ASSET_DIGEST_MISMATCH : CODE_ASSET_RULE_VERSION;
        err.path = old_rules.empty() ? path : old_rules;
        err.object_kind = OBJ_MODEL;
        return false;
    };
    bool ext_same = n.model.ext.size() == want_ext.size();
    for (size_t i = 0; ext_same && i < want_ext.size(); ++i)
        ext_same = n.model.ext[i].id == want_ext[i].id && n.model.ext[i].version == want_ext[i].version;
    if (!ext_same) return differs("/metadata/extensions");
    MiyuraDigestSet dg;
    if (!asset_model_digests(n.model, dg, err)) {
        err.path = "/editor/miyura_rig";
        return false;
    }
    const uint8_t* got[3] = {dg.topology, dg.config, dg.params};
    const char* dk[3] = {"topology", "config", "params"};
    for (int k = 0; k < 3; ++k)
        if (hex_bytes(got[k], 32) != want_digest[k]) return differs(std::string("/metadata/digests/") + dk[k]);

    // ---- commit: a pipeline context, built
    MiyuraRigAssetInfo& info = st.info;
    info.struct_size = sizeof info;
    info.mode = 0u;
    info.profile_version = MIYURA_PROFILE_VERSION_3;
    info.created_abi_major = st.created_abi[0];
    info.created_abi_minor = st.created_abi[1];
    info.chain_count = n.model.chain_count + n.model.sheet_count;
    info.collision_bone_count = 0u;
    info.output_bone_count = static_cast<uint32_t>(n.model.out_rows.size());
    info.extension_count = static_cast<uint32_t>(n.model.ext.size());
    info.flags = info_flags | MIYURA_RIG_ASSET_INFO_EDIT_STATE;
    info.reserved[0] = 3u;
    info.reserved[1] = 0u;
    st.bones.clear();
    n.asset = std::move(st);
    n.next_prim_id = std::max(n.next_prim_id, c.next_prim_id);
    c = std::move(n);
    return true;
}

}  // namespace miyura_rig
