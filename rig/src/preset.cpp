// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 预设 JSON 的解析、逐字段校验与导出实现（接口见 preset.h）。
#include "preset.h"

#include <cmath>

#include "rigext.h"
#include "rules.h"  // kMaxNameBytes
#include "schema.h"

namespace miyura_rig {

int32_t PresetSet::find(const std::string& name) const {
    for (size_t i = 0; i < presets.size(); ++i)
        if (presets[i].name == name) return static_cast<int32_t>(i);
    return -1;
}

namespace {

struct Range {
    bool has_lo = false, has_hi = false;
    float lo = 0.0f, hi = 0.0f;
    bool no_neg_zero = false;  // 拒收 -0.0f
};

Range any_finite() { return Range(); }
Range at_least(float lo) { Range r; r.has_lo = true; r.lo = lo; return r; }
Range between(float lo, float hi) { Range r; r.has_lo = r.has_hi = true; r.lo = lo; r.hi = hi; return r; }

bool in_range(float v, const Range& r) {
    if (r.no_neg_zero && v == 0.0f && std::signbit(v)) return false;
    if (r.has_lo && !(v >= r.lo)) return false;
    if (r.has_hi && !(v <= r.hi)) return false;
    return true;
}

bool scalar(Schema& sc, const json::Value& obj, const char* key, const Range& r, float& out) {
    const json::Value* v = sc.require(obj, key);
    if (!v) return false;
    sc.push(key);
    if (!sc.finite_float(*v, out)) return false;
    if (!in_range(out, r)) return sc.fail(CODE_OUT_OF_RANGE, v);
    sc.pop();
    return true;
}

// 解析一条曲线（路径由调用方已 push）。range 作用于每个常数 / 关键点值。
bool parse_curve(Schema& sc, const json::Value& v, const Range& r, Curve& out) {
    out = Curve();
    if (v.type == json::Type::Number) {
        if (!in_range(v.f, r)) return sc.fail(CODE_OUT_OF_RANGE, &v);
        out.is_constant = true;
        out.value = v.f;
        return true;
    }
    if (v.type != json::Type::Object) return sc.fail(CODE_TYPE_MISMATCH, &v);
    if (!sc.known_fields(v, {"keys"})) return false;
    const json::Value* keys = sc.require(v, "keys");
    if (!keys) return false;
    sc.push("keys");
    if (!sc.array(*keys)) return false;
    if (keys->arr.size() < 2 || keys->arr.size() > kMaxCurveKeys) return sc.fail(CODE_BAD_CURVE, keys);
    out.is_constant = false;
    for (size_t i = 0; i < keys->arr.size(); ++i) {
        const json::Value& kv = keys->arr[i];
        sc.push_index(i);
        if (!sc.array(kv)) return false;
        if (kv.arr.size() != 2) return sc.fail(CODE_BAD_CURVE, &kv);
        KeyPoint kp;
        sc.push_index(0);
        if (!sc.finite_float(kv.arr[0], kp.t)) return false;
        if (!(kp.t >= 0.0f && kp.t <= 1.0f)) return sc.fail(CODE_OUT_OF_RANGE, &kv.arr[0]);
        if (!out.keys.empty() && !(kp.t > out.keys.back().t)) return sc.fail(CODE_BAD_CURVE, &kv.arr[0]);
        sc.pop();
        sc.push_index(1);
        if (!sc.finite_float(kv.arr[1], kp.v)) return false;
        if (!in_range(kp.v, r)) return sc.fail(CODE_OUT_OF_RANGE, &kv.arr[1]);
        sc.pop();
        out.keys.push_back(kp);
        sc.pop();
    }
    sc.pop();
    return true;
}

bool hinge_order_ok(const Curve& lo, const Curve& hi) {
    auto check = [&](float t) { return eval_curve(lo, t) <= eval_curve(hi, t); };
    if (!check(0.0f) || !check(1.0f)) return false;
    for (const KeyPoint& k : lo.keys) if (!check(k.t)) return false;
    for (const KeyPoint& k : hi.keys) if (!check(k.t)) return false;
    return true;
}

bool parse_hinge_pair(Schema& sc, const json::Value& nodes, const char* key, Curve& c0, Curve& c1) {
    const json::Value* v = sc.require(nodes, key);
    if (!v) return false;
    sc.push(key);
    if (!sc.array(*v)) return false;
    if (v->arr.size() != 2) return sc.fail(CODE_BAD_CURVE, v);
    sc.push_index(0);
    if (!parse_curve(sc, v->arr[0], any_finite(), c0)) return false;
    sc.pop();
    sc.push_index(1);
    if (!parse_curve(sc, v->arr[1], any_finite(), c1)) return false;
    sc.pop();
    sc.pop();
    return true;
}

Range range_of(const ExtFieldDesc& f) {
    Range r;
    r.has_lo = f.has_lo;
    r.has_hi = f.has_hi;
    r.lo = f.lo;
    r.hi = f.hi;
    r.no_neg_zero = f.reject_neg_zero;
    return r;
}

// 解析一个扩展字段的值（路径由调用方已 push）。逐节点字段 = 曲线；逐链字段 = 数字或定长数组。
bool parse_ext_field(Schema& sc, const json::Value& v, const ExtFieldDesc& f, ExtFieldValue& out) {
    out = ExtFieldValue();
    const Range r = range_of(f);
    if (f.kind == ExtFieldKind::NodeCurve) {
        if (!parse_curve(sc, v, r, out.curve)) return false;
        out.present = true;
        return true;
    }
    auto one = [&](const json::Value& x, float& dst) {
        if (x.type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, &x);
        if (f.is_integer && !x.integral) return sc.fail(CODE_TYPE_MISMATCH, &x);
        dst = x.f;
        if (!in_range(dst, r)) return sc.fail(CODE_OUT_OF_RANGE, &x);
        return true;
    };
    if (f.comps == 1) {
        if (!one(v, out.v[0])) return false;
    } else {
        if (!sc.array(v)) return false;
        if (v.arr.size() != f.comps) return sc.fail(CODE_TYPE_MISMATCH, &v);
        for (uint32_t i = 0; i < f.comps; ++i) {
            sc.push_index(i);
            if (!one(v.arr[i], out.v[i])) return false;
            sc.pop();
        }
    }
    out.present = true;
    return true;
}

// "extensions": { "x1": { 字段: 值, ... }, ... }。路径由调用方已 push 到 extensions。
bool parse_extensions(Schema& sc, const json::Value& ev, Preset& p) {
    if (!sc.object(ev)) return false;
    const ExtRegistry& reg = default_registry();
    for (size_t i = 0; i < ev.keys.size(); ++i) {
        const std::string& key = ev.keys[i];
        const json::Value& val = ev.vals[i];
        const ExtDesc* d = reg.find_key(key);
        if (!d) return sc.fail_key(CODE_UNKNOWN_FIELD, key, &val);
        if (!d->wired) return sc.fail_key(CODE_EXT_NOT_IMPLEMENTED, key, &val);
        sc.push(key);
        PresetExt& pe = p.ext[d->id - 1];
        if (pe.present) return sc.fail(CODE_EXT_CONFLICT, &val);  // 旧写法（nodes 下）已给出同一扩展
        if (!sc.object(val)) return false;
        pe.fields.assign(d->field_count, ExtFieldValue());
        for (size_t k = 0; k < val.keys.size(); ++k) {
            const std::string& fname = val.keys[k];
            uint32_t fi = 0;
            for (; fi < d->field_count; ++fi)
                if (fname == d->fields[fi].name) break;
            if (fi == d->field_count) return sc.fail_key(CODE_UNKNOWN_FIELD, fname, &val.vals[k]);
            if (d->fields[fi].kind == ExtFieldKind::Instance) return sc.fail_key(CODE_EXT_INSTANCE_FIELD, fname, &val.vals[k]);
            sc.push(fname);
            if (!parse_ext_field(sc, val.vals[k], d->fields[fi], pe.fields[fi])) return false;
            sc.pop();
        }
        pe.present = true;
        sc.pop();
    }
    return true;
}

bool parse_nodes(Schema& sc, const json::Value& nodes, Preset& p) {
    if (!sc.object(nodes)) return false;
    if (!sc.known_fields(nodes, {"collision_radius", "weight", "inertia_cancel", "hinge_min", "hinge_max",
                                 "directional_force_mag", "directional_force_scale",
                                 "stiffness_scale", "damping_scale", "gravity_scale"}))
        return false;
    struct Item { const char* key; CurveId id; Range r; };
    const Item items[] = {
        {"collision_radius", CURVE_COLLISION_RADIUS, at_least(0.0f)},
        {"weight", CURVE_WEIGHT, at_least(kMinWeight)},
        {"inertia_cancel", CURVE_INERTIA_CANCEL, between(0.0f, 1.0f)},
        {"directional_force_mag", CURVE_DIRECTIONAL_FORCE_MAG, any_finite()},
        {"directional_force_scale", CURVE_DIRECTIONAL_FORCE_SCALE, at_least(0.0f)},
    };
    for (const Item& it : items) {
        const json::Value* v = sc.require(nodes, it.key);
        if (!v) return false;
        sc.push(it.key);
        if (!parse_curve(sc, *v, it.r, p.curves[it.id])) return false;
        sc.pop();
    }
    if (!parse_hinge_pair(sc, nodes, "hinge_min", p.curves[CURVE_HINGE_MIN_0], p.curves[CURVE_HINGE_MIN_1])) return false;
    if (!parse_hinge_pair(sc, nodes, "hinge_max", p.curves[CURVE_HINGE_MAX_0], p.curves[CURVE_HINGE_MAX_1])) return false;
    for (int a = 0; a < 2; ++a) {
        if (!hinge_order_ok(p.curves[CURVE_HINGE_MIN_0 + a], p.curves[CURVE_HINGE_MAX_0 + a])) {
            sc.push("hinge_min");
            sc.push_index(static_cast<size_t>(a));
            return sc.fail(CODE_HINGE_ORDER, &nodes);
        }
    }
    // 扩展的旧写法：写在 nodes 下的字段（X1 的三条倍乘曲线）等价于 extensions.<key>.<字段>
    const ExtRegistry& reg = default_registry();
    for (uint32_t ri = 0; ri < reg.count; ++ri) {
        const ExtDesc* d = reg.items[ri];
        if (!d->wired || !d->legacy_nodes_alias) continue;
        for (uint32_t fi = 0; fi < d->field_count; ++fi) {
            const ExtFieldDesc& fd = d->fields[fi];
            if (fd.kind != ExtFieldKind::NodeCurve) continue;
            const json::Value* v = nodes.find(fd.name);
            if (!v) continue;
            PresetExt& pe = p.ext[d->id - 1];
            if (!pe.present) {
                pe.present = true;
                pe.fields.assign(d->field_count, ExtFieldValue());
            }
            sc.push(fd.name);
            if (!parse_ext_field(sc, *v, fd, pe.fields[fi])) return false;
            sc.pop();
        }
    }
    return true;
}

bool parse_chain(Schema& sc, const json::Value& chain, ChainParams& c) {
    if (!sc.object(chain)) return false;
    if (!sc.known_fields(chain, {"gravity", "stiffness", "air_resistance", "wetness", "wind_coeff",
                                 "chain_friction", "move_cancel", "collision_mode", "directional_force_dir",
                                 "compute_mode", "first_pass_priority", "retention_k"}))
        return false;
    if (!scalar(sc, chain, "gravity", at_least(0.0f), c.gravity)) return false;
    if (!scalar(sc, chain, "stiffness", at_least(0.0f), c.stiffness)) return false;
    if (!scalar(sc, chain, "air_resistance", between(0.0f, 1.0f), c.air_resistance)) return false;
    if (!scalar(sc, chain, "wetness", between(0.0f, 1.0f), c.wetness)) return false;
    if (!scalar(sc, chain, "wind_coeff", at_least(0.0f), c.wind_coeff)) return false;
    if (!scalar(sc, chain, "chain_friction", at_least(0.0f), c.chain_friction)) return false;
    {
        const json::Value* v = sc.require(chain, "move_cancel");
        if (!v) return false;
        sc.push("move_cancel");
        if (!sc.finite_float(*v, c.move_cancel)) return false;
        bool ok = (c.move_cancel == -1.0f) || (c.move_cancel >= 0.0f && c.move_cancel <= 1.0f);
        if (!ok) return sc.fail(CODE_OUT_OF_RANGE, v);
        sc.pop();
    }
    {
        const json::Value* v = sc.require(chain, "collision_mode");
        if (!v) return false;
        sc.push("collision_mode");
        if (v->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, v);
        uint64_t m;
        if (!v->as_uint64(m)) return sc.fail(v->integral ? CODE_BAD_ENUM : CODE_TYPE_MISMATCH, v);
        if (m > 2) return sc.fail(CODE_BAD_ENUM, v);
        c.collision_mode = static_cast<uint32_t>(m);
        sc.pop();
    }
    // 高级可选字段
    if (const json::Value* v = chain.find("directional_force_dir")) {
        sc.push("directional_force_dir");
        if (v->type != json::Type::Array) return sc.fail(CODE_TYPE_MISMATCH, v);
        if (v->arr.size() != 3) return sc.fail(CODE_OUT_OF_RANGE, v);
        for (size_t k = 0; k < 3; ++k) {
            sc.push_index(k);
            if (!sc.finite_float(v->arr[k], c.df_dir[k])) return false;
            sc.pop();
        }
        sc.pop();
    }
    struct IntKey { const char* k; uint64_t lo, hi; uint32_t* dst; };
    const IntKey ik[] = {{"compute_mode", 0, 2, &c.compute_mode},
                         {"first_pass_priority", 0, 1, &c.first_pass_priority},
                         {"retention_k", 0, 256, &c.retention_k}};
    for (const IntKey& k : ik) {
        const json::Value* v = chain.find(k.k);
        if (!v) continue;
        sc.push(k.k);
        if (v->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, v);
        uint64_t u;
        if (!v->as_uint64(u)) return sc.fail(v->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, v);
        if (u < k.lo || u > k.hi) return sc.fail(CODE_OUT_OF_RANGE, v);
        *k.dst = static_cast<uint32_t>(u);
        sc.pop();
    }
    return true;
}

bool parse_wind(Schema& sc, const json::Value& w, WindParams& p) {
    if (!sc.object(w)) return false;
    if (!sc.known_fields(w, {"seed", "frequency", "amplitude", "sync"})) return false;
    const json::Value* v = sc.require(w, "seed");
    if (!v) return false;
    sc.push("seed");
    if (v->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, v);
    if (!v->as_uint64(p.seed)) return sc.fail(v->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, v);
    sc.pop();
    if (!scalar(sc, w, "frequency", at_least(0.0f), p.frequency)) return false;
    if (!scalar(sc, w, "amplitude", at_least(0.0f), p.amplitude)) return false;
    if (!scalar(sc, w, "sync", between(0.0f, 1.0f), p.sync)) return false;
    return true;
}

bool parse_hinge_curvature(Schema& sc, const json::Value& h, HingeCurvature& c) {
    if (!sc.object(h)) return false;
    if (!sc.known_fields(h, {"ref_length", "apply_max_halfwidth", "min_halfwidth", "max_halfwidth", "chain_min_total",
                             "node_cap", "short_chain", "curl_protect"}))
        return false;
    if (!scalar(sc, h, "ref_length", at_least(1.0e-4f), c.ref_length)) return false;
    if (!scalar(sc, h, "apply_max_halfwidth", at_least(1.0e-4f), c.apply_max_halfwidth)) return false;
    if (!scalar(sc, h, "min_halfwidth", at_least(0.0f), c.min_halfwidth)) return false;
    if (!scalar(sc, h, "max_halfwidth", at_least(0.0f), c.max_halfwidth)) return false;
    if (c.max_halfwidth < c.min_halfwidth) {
        sc.push("max_halfwidth");
        return sc.fail(CODE_OUT_OF_RANGE, h.find("max_halfwidth"));
    }
    if (!scalar(sc, h, "chain_min_total", at_least(0.0f), c.chain_min_total)) return false;
    if (!scalar(sc, h, "node_cap", at_least(1.0e-4f), c.node_cap)) return false;
    if (const json::Value* sv = h.find("short_chain")) {
        sc.push("short_chain");
        if (!sc.object(*sv)) return false;
        if (!sc.known_fields(*sv, {"max_nodes", "first", "rest"})) return false;
        const json::Value* v = sc.require(*sv, "max_nodes");
        if (!v) return false;
        sc.push("max_nodes");
        if (v->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, v);
        uint64_t n;
        if (!v->as_uint64(n)) return sc.fail(v->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, v);
        if (n < 2 || n > 64) return sc.fail(CODE_OUT_OF_RANGE, v);
        c.short_chain.max_nodes = static_cast<uint32_t>(n);
        sc.pop();
        if (!scalar(sc, *sv, "first", at_least(0.0f), c.short_chain.first)) return false;
        if (!scalar(sc, *sv, "rest", at_least(0.0f), c.short_chain.rest)) return false;
        c.short_chain.present = true;
        sc.pop();
    }
    if (const json::Value* cv = h.find("curl_protect")) {
        sc.push("curl_protect");
        if (!sc.object(*cv)) return false;
        if (!sc.known_fields(*cv, {"min_angle", "ratio", "min_halfwidth", "max_halfwidth"})) return false;
        if (!scalar(sc, *cv, "min_angle", at_least(0.0f), c.curl_protect.min_angle)) return false;
        if (!scalar(sc, *cv, "ratio", at_least(0.0f), c.curl_protect.ratio)) return false;
        if (!scalar(sc, *cv, "min_halfwidth", at_least(0.0f), c.curl_protect.min_halfwidth)) return false;
        if (!scalar(sc, *cv, "max_halfwidth", at_least(0.0f), c.curl_protect.max_halfwidth)) return false;
        if (c.curl_protect.max_halfwidth < c.curl_protect.min_halfwidth) {
            sc.push("max_halfwidth");
            return sc.fail(CODE_OUT_OF_RANGE, cv->find("max_halfwidth"));
        }
        c.curl_protect.present = true;
        sc.pop();
    }
    c.present = true;
    return true;
}

bool parse_hinge_radial(Schema& sc, const json::Value& h, HingeRadial& r) {
    if (!sc.object(h)) return false;
    if (!sc.known_fields(h, {"inward", "outward", "tangent"})) return false;
    if (!scalar(sc, h, "inward", at_least(0.0f), r.inward)) return false;
    if (!scalar(sc, h, "outward", at_least(0.0f), r.outward)) return false;
    if (!scalar(sc, h, "tangent", at_least(0.0f), r.tangent)) return false;
    r.present = true;
    return true;
}

bool parse_stiffness_profile(Schema& sc, const json::Value& h, StiffnessProfile& sp) {
    if (!sc.object(h)) return false;
    if (!sc.known_fields(h, {"k_root", "k_mid", "k_curl", "curl_lo", "curl_hi", "ref_seg_length"})) return false;
    if (!scalar(sc, h, "k_root", at_least(0.0f), sp.k_root)) return false;
    if (!scalar(sc, h, "k_mid", at_least(0.0f), sp.k_mid)) return false;
    if (!scalar(sc, h, "k_curl", at_least(0.0f), sp.k_curl)) return false;
    if (!scalar(sc, h, "curl_lo", at_least(0.0f), sp.curl_lo)) return false;
    if (!scalar(sc, h, "curl_hi", at_least(0.0f), sp.curl_hi)) return false;
    if (const json::Value* f = h.find("ref_seg_length")) {  // 可选，缺省 0 = 关闭
        sc.push("ref_seg_length");
        if (!sc.finite_float(*f, sp.ref_seg_length)) return false;
        if (!in_range(sp.ref_seg_length, at_least(0.0f))) return sc.fail(CODE_OUT_OF_RANGE, f);
        sc.pop();
    }
    if (!(sp.curl_hi > sp.curl_lo)) {
        sc.push("curl_hi");
        return sc.fail(CODE_OUT_OF_RANGE, h.find("curl_hi"));
    }
    sp.present = true;
    return true;
}

}  // namespace

bool load_preset_set(const json::Value& doc, PresetSet& out, Error& err) {
    Schema sc(err);
    err = Error();
    err.object_kind = 1;
    out = PresetSet();
    if (!sc.object(doc)) return false;
    if (!sc.known_fields(doc, {"schema_version", "presets"})) return false;

    const json::Value* ver = sc.require(doc, "schema_version");
    if (!ver) return false;
    sc.push("schema_version");
    if (ver->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, ver);
    uint64_t vnum = 0;
    if (!ver->as_uint64(vnum) || vnum != 1) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, ver);
    sc.pop();

    const json::Value* list = sc.require(doc, "presets");
    if (!list) return false;
    sc.push("presets");
    if (!sc.array(*list)) return false;
    if (list->arr.size() > kMaxPresets) return sc.fail(CODE_LIMIT_EXCEEDED, list);
    for (size_t i = 0; i < list->arr.size(); ++i) {
        const json::Value& pv = list->arr[i];
        sc.push_index(i);
        err.object_kind = 3;
        err.object_index = static_cast<int32_t>(i);
        if (!sc.object(pv)) return false;
        if (!sc.known_fields(pv, {"name", "note", "label", "chain", "nodes", "wind", "extensions", "hinge_curvature",
                                  "hinge_radial", "stiffness_profile", "collision_margin", "auto_orient_ref",
                                  "auto_root_exit", "build_hinge_yield"}))
            return false;
        Preset p;
        const json::Value* f = sc.require(pv, "name");
        if (!f) return false;
        sc.push("name");
        if (!sc.string(*f, p.name, kMaxNameBytes, true)) return false;
        for (const Preset& q : out.presets)
            if (q.name == p.name) return sc.fail(CODE_DUPLICATE_NAME, f);
        sc.pop();
        if ((f = pv.find("note")) != nullptr) {
            sc.push("note");
            if (!sc.string(*f, p.note, 4096, false)) return false;
            sc.pop();
        }
        if ((f = pv.find("label")) != nullptr) {
            sc.push("label");
            if (!sc.string(*f, p.label, 4096, false)) return false;
            sc.pop();
        }
        f = sc.require(pv, "chain");
        if (!f) return false;
        sc.push("chain");
        if (!parse_chain(sc, *f, p.chain)) return false;
        sc.pop();
        f = sc.require(pv, "nodes");
        if (!f) return false;
        sc.push("nodes");
        if (!parse_nodes(sc, *f, p)) return false;
        sc.pop();
        if ((f = pv.find("extensions")) != nullptr) {
            sc.push("extensions");
            if (!parse_extensions(sc, *f, p)) return false;
            sc.pop();
        }
        if ((f = pv.find("wind")) != nullptr) {
            sc.push("wind");
            if (!parse_wind(sc, *f, p.wind)) return false;
            p.has_wind = true;
            sc.pop();
        }
        if ((f = pv.find("hinge_curvature")) != nullptr) {
            sc.push("hinge_curvature");
            if (!parse_hinge_curvature(sc, *f, p.hinge_curvature)) return false;
            sc.pop();
        }
        if ((f = pv.find("hinge_radial")) != nullptr) {
            sc.push("hinge_radial");
            if (!parse_hinge_radial(sc, *f, p.hinge_radial)) return false;
            sc.pop();
        }
        if ((f = pv.find("stiffness_profile")) != nullptr) {
            sc.push("stiffness_profile");
            if (!parse_stiffness_profile(sc, *f, p.stiffness_profile)) return false;
            sc.pop();
        }
        if ((f = pv.find("collision_margin")) != nullptr) {
            sc.push("collision_margin");
            if (!sc.finite_float(*f, p.collision_margin)) return false;
            if (!in_range(p.collision_margin, at_least(0.0f))) return sc.fail(CODE_OUT_OF_RANGE, f);
            sc.pop();
        }
        if ((f = pv.find("auto_orient_ref")) != nullptr) {
            sc.push("auto_orient_ref");
            if (f->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, f);
            uint64_t u;
            if (!f->as_uint64(u)) return sc.fail(f->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, f);
            if (u > 1) return sc.fail(CODE_OUT_OF_RANGE, f);
            p.auto_orient_ref = u == 1;
            sc.pop();
        }
        // 0 / 1 开关，默认 1；导出只写 0
        for (const char* key : {"auto_root_exit", "build_hinge_yield"}) {
            if ((f = pv.find(key)) == nullptr) continue;
            sc.push(key);
            if (f->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, f);
            uint64_t u;
            if (!f->as_uint64(u)) return sc.fail(f->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, f);
            if (u > 1) return sc.fail(CODE_OUT_OF_RANGE, f);
            (key[0] == 'a' ? p.auto_root_exit : p.build_hinge_yield) = u == 1;
            sc.pop();
        }
        out.presets.push_back(std::move(p));
        sc.pop();
    }
    sc.pop();
    err = Error();
    return true;
}

}  // namespace miyura_rig

// ======================================================================：预设编辑与导出
#include <charconv>

namespace miyura_rig {
namespace {

enum class SlotKind { ChainFloat, MoveCancel, Mode, CurveSlot, WindSeed, WindFloat };

// 原生参数槽：名称（参数元数据名）-> 预设里的位置与取值范围。范围与 load_preset_set 的解析逐项一致。
struct Slot {
    const char* name;
    SlotKind kind;
    float ChainParams::*cf;
    float WindParams::*wf;
    uint32_t curve;
    Range r;
    const char* seg;  // JSON 段："chain" / "nodes" / "wind"
    const char* key;  // JSON 键
    int index;        // 铰链数组下标；否则 -1
};

const Slot* slots(size_t& n) {
    static const Slot k[] = {
        {"gravity", SlotKind::ChainFloat, &ChainParams::gravity, nullptr, 0, at_least(0.0f), "chain", "gravity", -1},
        {"stiffness", SlotKind::ChainFloat, &ChainParams::stiffness, nullptr, 0, at_least(0.0f), "chain", "stiffness", -1},
        {"air_resistance", SlotKind::ChainFloat, &ChainParams::air_resistance, nullptr, 0, between(0.0f, 1.0f), "chain", "air_resistance", -1},
        {"wetness", SlotKind::ChainFloat, &ChainParams::wetness, nullptr, 0, between(0.0f, 1.0f), "chain", "wetness", -1},
        {"wind_coeff", SlotKind::ChainFloat, &ChainParams::wind_coeff, nullptr, 0, at_least(0.0f), "chain", "wind_coeff", -1},
        {"chain_friction", SlotKind::ChainFloat, &ChainParams::chain_friction, nullptr, 0, at_least(0.0f), "chain", "chain_friction", -1},
        {"move_cancel", SlotKind::MoveCancel, nullptr, nullptr, 0, any_finite(), "chain", "move_cancel", -1},
        {"collision_mode", SlotKind::Mode, nullptr, nullptr, 0, any_finite(), "chain", "collision_mode", -1},
        {"collision_radius", SlotKind::CurveSlot, nullptr, nullptr, CURVE_COLLISION_RADIUS, at_least(0.0f), "nodes", "collision_radius", -1},
        {"weight", SlotKind::CurveSlot, nullptr, nullptr, CURVE_WEIGHT, at_least(kMinWeight), "nodes", "weight", -1},
        {"inertia_cancel", SlotKind::CurveSlot, nullptr, nullptr, CURVE_INERTIA_CANCEL, between(0.0f, 1.0f), "nodes", "inertia_cancel", -1},
        {"hinge_min[0]", SlotKind::CurveSlot, nullptr, nullptr, CURVE_HINGE_MIN_0, any_finite(), "nodes", "hinge_min", 0},
        {"hinge_min[1]", SlotKind::CurveSlot, nullptr, nullptr, CURVE_HINGE_MIN_1, any_finite(), "nodes", "hinge_min", 1},
        {"hinge_max[0]", SlotKind::CurveSlot, nullptr, nullptr, CURVE_HINGE_MAX_0, any_finite(), "nodes", "hinge_max", 0},
        {"hinge_max[1]", SlotKind::CurveSlot, nullptr, nullptr, CURVE_HINGE_MAX_1, any_finite(), "nodes", "hinge_max", 1},
        {"directional_force_mag", SlotKind::CurveSlot, nullptr, nullptr, CURVE_DIRECTIONAL_FORCE_MAG, any_finite(), "nodes", "directional_force_mag", -1},
        {"directional_force_scale", SlotKind::CurveSlot, nullptr, nullptr, CURVE_DIRECTIONAL_FORCE_SCALE, at_least(0.0f), "nodes", "directional_force_scale", -1},
        {"wind.seed", SlotKind::WindSeed, nullptr, nullptr, 0, any_finite(), "wind", "seed", -1},
        {"wind.frequency", SlotKind::WindFloat, nullptr, &WindParams::frequency, 0, at_least(0.0f), "wind", "frequency", -1},
        {"wind.amplitude", SlotKind::WindFloat, nullptr, &WindParams::amplitude, 0, at_least(0.0f), "wind", "amplitude", -1},
        {"wind.sync", SlotKind::WindFloat, nullptr, &WindParams::sync, 0, between(0.0f, 1.0f), "wind", "sync", -1},
    };
    n = sizeof k / sizeof k[0];
    return k;
}

const Slot* find_slot(std::string_view name) {
    size_t n = 0;
    const Slot* k = slots(n);
    for (size_t i = 0; i < n; ++i)
        if (name == k[i].name) return &k[i];
    return nullptr;
}

// 扩展参数名 "xN.field" -> 描述与字段下标
struct ExtRef {
    const ExtDesc* d = nullptr;
    uint32_t fi = 0;
};

// 返回 CODE_NONE 或错误码（NOT_FOUND / EXT_NOT_IMPLEMENTED）
uint32_t find_ext_field(std::string_view name, ExtRef& out) {
    const size_t dot = name.find('.');
    if (dot == std::string_view::npos) return CODE_NOT_FOUND;
    const ExtDesc* d = default_registry().find_key(name.substr(0, dot));
    if (!d) return CODE_NOT_FOUND;
    if (!d->wired) return CODE_EXT_NOT_IMPLEMENTED;
    const std::string_view f = name.substr(dot + 1);
    for (uint32_t i = 0; i < d->field_count; ++i)
        if (f == d->fields[i].name) {
            out.d = d;
            out.fi = i;
            return CODE_NONE;
        }
    return CODE_NOT_FOUND;
}

bool fail_at(Error& e, size_t pi, uint32_t code, std::initializer_list<std::string_view> toks) {
    e = Error();
    e.code = code;
    e.object_kind = OBJ_PRESET;
    e.object_index = static_cast<int32_t>(pi);
    std::string p;
    pointer_append(p, "presets");
    pointer_append(p, std::to_string(pi));
    for (std::string_view t : toks) pointer_append(p, std::string(t));
    e.path = p;
    return false;
}

bool integral(float x) { return std::floor(x) == x; }

Curve const_curve(float v) {
    Curve c;
    c.is_constant = true;
    c.value = v;
    return c;
}

float curve_at0(const Curve& c) { return c.is_constant ? c.value : eval_curve(c, 0.0f); }

}  // namespace

bool preset_set_param(Preset& p, size_t pi, std::string_view name, const float* v, uint32_t count, Error& err) {
    err = Error();
    if (!v || count == 0) return fail_at(err, pi, CODE_TYPE_MISMATCH, {name});
    Preset w = p;
    if (const Slot* s = find_slot(name)) {
        auto fail = [&](uint32_t code) {
            if (s->index >= 0) {
                const std::string ix = std::to_string(s->index);
                return fail_at(err, pi, code, {s->seg, s->key, ix});
            }
            return fail_at(err, pi, code, {s->seg, s->key});
        };
        if (count != 1) return fail(CODE_TYPE_MISMATCH);
        const float x = v[0];
        if (!std::isfinite(x)) return fail(CODE_OUT_OF_RANGE);
        switch (s->kind) {
            case SlotKind::ChainFloat:
                if (!in_range(x, s->r)) return fail(CODE_OUT_OF_RANGE);
                w.chain.*(s->cf) = x;
                break;
            case SlotKind::MoveCancel:
                if (!(x == -1.0f || (x >= 0.0f && x <= 1.0f))) return fail(CODE_OUT_OF_RANGE);
                w.chain.move_cancel = x;
                break;
            case SlotKind::Mode:
                if (!integral(x)) return fail(CODE_TYPE_MISMATCH);
                if (x < 0.0f || x > 2.0f) return fail(CODE_BAD_ENUM);
                w.chain.collision_mode = static_cast<uint32_t>(x);
                break;
            case SlotKind::CurveSlot: {
                if (!in_range(x, s->r)) return fail(CODE_OUT_OF_RANGE);
                w.curves[s->curve] = const_curve(x);
                if (s->index >= 0) {
                    const uint32_t a = static_cast<uint32_t>(s->index);
                    if (!hinge_order_ok(w.curves[CURVE_HINGE_MIN_0 + a], w.curves[CURVE_HINGE_MAX_0 + a]))
                        return fail_at(err, pi, CODE_HINGE_ORDER, {"nodes", "hinge_min", std::to_string(a)});
                }
                break;
            }
            case SlotKind::WindSeed:
            case SlotKind::WindFloat:
                if (s->kind == SlotKind::WindSeed) {
                    if (!integral(x)) return fail(CODE_TYPE_MISMATCH);
                    if (x < 0.0f || x > static_cast<float>(kMaxExactSeed)) return fail(CODE_OUT_OF_RANGE);
                } else if (!in_range(x, s->r)) {
                    return fail(CODE_OUT_OF_RANGE);
                }
                if (!w.has_wind) {
                    w.has_wind = true;
                    w.wind = WindParams();
                }
                if (s->kind == SlotKind::WindSeed) w.wind.seed = static_cast<uint64_t>(x);
                else w.wind.*(s->wf) = x;
                break;
        }
        p = std::move(w);
        return true;
    }
    ExtRef er;
    if (uint32_t code = find_ext_field(name, er)) return fail_at(err, pi, code, {name});
    const ExtDesc& d = *er.d;
    const ExtFieldDesc& fd = d.fields[er.fi];
    const std::string key = d.key;
    auto fail = [&](uint32_t code) { return fail_at(err, pi, code, {"extensions", key, fd.name}); };
    if (fd.kind == ExtFieldKind::Instance) return fail(CODE_EXT_INSTANCE_FIELD);
    const Range r = range_of(fd);
    auto check = [&](float x) -> uint32_t {
        if (!std::isfinite(x)) return CODE_OUT_OF_RANGE;
        if (fd.is_integer && !integral(x)) return CODE_TYPE_MISMATCH;
        if (!in_range(x, r)) return CODE_OUT_OF_RANGE;
        return CODE_NONE;
    };
    const uint32_t comps = fd.kind == ExtFieldKind::NodeCurve ? 1u : fd.comps;
    if (count != comps && !(comps > 1 && count == 1)) return fail(CODE_TYPE_MISMATCH);
    for (uint32_t i = 0; i < count; ++i)
        if (uint32_t code = check(v[i])) return fail(code);
    PresetExt& pe = w.ext[d.id - 1];
    if (!pe.present) {
        pe.present = true;
        pe.fields.assign(d.field_count, ExtFieldValue());
    }
    ExtFieldValue& fv = pe.fields[er.fi];
    if (fd.kind == ExtFieldKind::NodeCurve) {
        fv.curve = const_curve(v[0]);
    } else {
        if (!fv.present)
            for (uint32_t i = 0; i < 4; ++i) fv.v[i] = fd.neutral[i];  // 首次只给分量 0 时，其余分量取中性值
        for (uint32_t i = 0; i < count; ++i) fv.v[i] = v[i];
    }
    fv.present = true;
    p = std::move(w);
    return true;
}

bool preset_get_param(const Preset& p, size_t pi, std::string_view name, float* out, uint32_t cap, uint32_t* count,
                      uint32_t* flags, Error& err) {
    err = Error();
    float tmp[4] = {};
    uint32_t n = 1, fl = 0;
    if (const Slot* s = find_slot(name)) {
        switch (s->kind) {
            case SlotKind::ChainFloat: tmp[0] = p.chain.*(s->cf); break;
            case SlotKind::MoveCancel: tmp[0] = p.chain.move_cancel; break;
            case SlotKind::Mode: tmp[0] = static_cast<float>(p.chain.collision_mode); break;
            case SlotKind::CurveSlot:
                tmp[0] = curve_at0(p.curves[s->curve]);
                if (!p.curves[s->curve].is_constant) fl |= kParamFlagNonConstCurve;
                break;
            case SlotKind::WindSeed:
            case SlotKind::WindFloat: {
                const WindParams w = p.has_wind ? p.wind : WindParams();
                if (!p.has_wind) fl |= kParamFlagUnset;
                if (s->kind == SlotKind::WindSeed) {
                    tmp[0] = static_cast<float>(w.seed);
                    if (w.seed > kMaxExactSeed) fl |= kParamFlagLossy;
                } else {
                    tmp[0] = w.*(s->wf);
                }
                break;
            }
        }
    } else {
        ExtRef er;
        if (uint32_t code = find_ext_field(name, er)) return fail_at(err, pi, code, {name});
        const ExtDesc& d = *er.d;
        const ExtFieldDesc& fd = d.fields[er.fi];
        if (fd.kind == ExtFieldKind::Instance) return fail_at(err, pi, CODE_EXT_INSTANCE_FIELD, {"extensions", d.key, fd.name});
        const PresetExt& pe = p.ext[d.id - 1];
        const ExtFieldValue* fv = pe.present && er.fi < pe.fields.size() && pe.fields[er.fi].present ? &pe.fields[er.fi] : nullptr;
        n = fd.kind == ExtFieldKind::NodeCurve ? 1u : fd.comps;
        for (uint32_t i = 0; i < n; ++i) tmp[i] = fd.neutral[i];
        if (!fv) {
            fl |= kParamFlagUnset;
        } else if (fd.kind == ExtFieldKind::NodeCurve) {
            tmp[0] = curve_at0(fv->curve);
            if (!fv->curve.is_constant) fl |= kParamFlagNonConstCurve;
        } else {
            for (uint32_t i = 0; i < n; ++i) tmp[i] = fv->v[i];
        }
    }
    if (count) *count = n;
    if (cap < n) return fail_at(err, pi, CODE_LIMIT_EXCEEDED, {name});
    for (uint32_t i = 0; i < n; ++i) out[i] = tmp[i];
    if (flags) *flags = fl;
    return true;
}

namespace {

void put_u(std::string& o, uint64_t v) {
    char b[24];
    o.append(b, std::to_chars(b, b + sizeof b, v).ptr);
}

void put_f(std::string& o, float v) {
    char b[48];
    o.append(b, std::to_chars(b, b + sizeof b, v).ptr);  // 最短十进制，保证逐位往返
}

// 整数字段：按整数词法写（"1e+06" 之类的科学计数写法会被整数字段拒收）；-0 保持 "-0"
void put_int_f(std::string& o, float v) {
    if (v == 0.0f && std::signbit(v)) {
        o += "-0";
        return;
    }
    char b[24];
    o.append(b, std::to_chars(b, b + sizeof b, static_cast<long long>(v)).ptr);
}

void put_str(std::string& o, const std::string& s) {
    o.push_back('"');
    for (unsigned char c : s) {
        if (c == '"') {
            o += "\\\"";
        } else if (c == '\\') {
            o += "\\\\";
        } else if (c < 0x20) {
            static const char hex[] = "0123456789abcdef";
            o += "\\u00";
            o.push_back(hex[c >> 4]);
            o.push_back(hex[c & 15]);
        } else {
            o.push_back(static_cast<char>(c));
        }
    }
    o.push_back('"');
}

void put_curve(std::string& o, const Curve& c) {
    if (c.is_constant) {
        put_f(o, c.value);
        return;
    }
    o += "{\"keys\":[";
    for (size_t i = 0; i < c.keys.size(); ++i) {
        if (i) o.push_back(',');
        o.push_back('[');
        put_f(o, c.keys[i].t);
        o.push_back(',');
        put_f(o, c.keys[i].v);
        o.push_back(']');
    }
    o += "]}";
}

void put_key(std::string& o, const char* k) {
    put_str(o, k);
    o.push_back(':');
}

void export_one(std::string& o, const Preset& p) {
    o += "{\"name\":";
    put_str(o, p.name);
    if (!p.note.empty()) {
        o += ",\"note\":";
        put_str(o, p.note);
    }
    if (!p.label.empty()) {
        o += ",\"label\":";
        put_str(o, p.label);
    }
    const ChainParams& c = p.chain;
    o += ",\"chain\":{";
    const struct { const char* k; float v; } cf[] = {{"gravity", c.gravity}, {"stiffness", c.stiffness},
        {"air_resistance", c.air_resistance}, {"wetness", c.wetness}, {"wind_coeff", c.wind_coeff},
        {"chain_friction", c.chain_friction}, {"move_cancel", c.move_cancel}};
    for (const auto& e : cf) {
        put_key(o, e.k);
        put_f(o, e.v);
        o.push_back(',');
    }
    o += "\"collision_mode\":";
    put_u(o, c.collision_mode);
    // 只写非缺省值（旧预设导出逐字节不变）
    if (c.df_dir[0] != 0.0f || c.df_dir[1] != 0.0f || c.df_dir[2] != 0.0f) {
        o += ",\"directional_force_dir\":[";
        for (int k = 0; k < 3; ++k) {
            if (k) o.push_back(',');
            put_f(o, c.df_dir[k]);
        }
        o.push_back(']');
    }
    if (c.compute_mode != 0u) {
        o += ",\"compute_mode\":";
        put_u(o, c.compute_mode);
    }
    if (c.first_pass_priority != 1u) {
        o += ",\"first_pass_priority\":";
        put_u(o, c.first_pass_priority);
    }
    if (c.retention_k != 0u) {
        o += ",\"retention_k\":";
        put_u(o, c.retention_k);
    }
    o += "},\"nodes\":{";
    const struct { const char* k; CurveId id; } nc[] = {{"collision_radius", CURVE_COLLISION_RADIUS},
        {"weight", CURVE_WEIGHT}, {"inertia_cancel", CURVE_INERTIA_CANCEL}};
    for (const auto& e : nc) {
        put_key(o, e.k);
        put_curve(o, p.curves[e.id]);
        o.push_back(',');
    }
    for (int m = 0; m < 2; ++m) {
        put_key(o, m == 0 ? "hinge_min" : "hinge_max");
        o.push_back('[');
        put_curve(o, p.curves[(m == 0 ? CURVE_HINGE_MIN_0 : CURVE_HINGE_MAX_0)]);
        o.push_back(',');
        put_curve(o, p.curves[(m == 0 ? CURVE_HINGE_MIN_1 : CURVE_HINGE_MAX_1)]);
        o += "],";
    }
    o += "\"directional_force_mag\":";
    put_curve(o, p.curves[CURVE_DIRECTIONAL_FORCE_MAG]);
    o += ",\"directional_force_scale\":";
    put_curve(o, p.curves[CURVE_DIRECTIONAL_FORCE_SCALE]);
    o.push_back('}');
    bool any_ext = false;
    for (uint32_t k = 0; k < kMaxExt; ++k) {
        const PresetExt& pe = p.ext[k];
        const ExtDesc* d = default_registry().find_id(k + 1);
        if (!pe.present || !d) continue;
        o += any_ext ? "," : ",\"extensions\":{";
        any_ext = true;
        put_str(o, d->key);
        o += ":{";
        bool first = true;
        for (uint32_t fi = 0; fi < d->field_count && fi < pe.fields.size(); ++fi) {
            const ExtFieldValue& fv = pe.fields[fi];
            const ExtFieldDesc& fd = d->fields[fi];
            if (!fv.present) continue;
            if (!first) o.push_back(',');
            first = false;
            put_key(o, fd.name);
            if (fd.kind == ExtFieldKind::NodeCurve) {
                put_curve(o, fv.curve);
                continue;
            }
            if (fd.comps > 1) o.push_back('[');
            for (uint32_t i = 0; i < fd.comps; ++i) {
                if (i) o.push_back(',');
                if (fd.is_integer) put_int_f(o, fv.v[i]);
                else put_f(o, fv.v[i]);
            }
            if (fd.comps > 1) o.push_back(']');
        }
        o.push_back('}');
    }
    if (any_ext) o.push_back('}');
    if (p.has_wind) {
        o += ",\"wind\":{\"seed\":";
        put_u(o, p.wind.seed);
        o += ",\"frequency\":";
        put_f(o, p.wind.frequency);
        o += ",\"amplitude\":";
        put_f(o, p.wind.amplitude);
        o += ",\"sync\":";
        put_f(o, p.wind.sync);
        o.push_back('}');
    }
    if (p.hinge_curvature.present) {
        const HingeCurvature& h = p.hinge_curvature;
        const struct { const char* k; float v; } hf[] = {{"ref_length", h.ref_length},
            {"apply_max_halfwidth", h.apply_max_halfwidth}, {"min_halfwidth", h.min_halfwidth},
            {"max_halfwidth", h.max_halfwidth}, {"chain_min_total", h.chain_min_total}, {"node_cap", h.node_cap}};
        o += ",\"hinge_curvature\":{";
        for (size_t i = 0; i < 6; ++i) {
            if (i) o.push_back(',');
            put_key(o, hf[i].k);
            put_f(o, hf[i].v);
        }
        if (h.short_chain.present) {
            o += ",\"short_chain\":{\"max_nodes\":";
            put_u(o, h.short_chain.max_nodes);
            o += ",\"first\":";
            put_f(o, h.short_chain.first);
            o += ",\"rest\":";
            put_f(o, h.short_chain.rest);
            o.push_back('}');
        }
        if (h.curl_protect.present) {
            o += ",\"curl_protect\":{\"min_angle\":";
            put_f(o, h.curl_protect.min_angle);
            o += ",\"ratio\":";
            put_f(o, h.curl_protect.ratio);
            o += ",\"min_halfwidth\":";
            put_f(o, h.curl_protect.min_halfwidth);
            o += ",\"max_halfwidth\":";
            put_f(o, h.curl_protect.max_halfwidth);
            o.push_back('}');
        }
        o.push_back('}');
    }
    if (p.hinge_radial.present) {
        o += ",\"hinge_radial\":{\"inward\":";
        put_f(o, p.hinge_radial.inward);
        o += ",\"outward\":";
        put_f(o, p.hinge_radial.outward);
        o += ",\"tangent\":";
        put_f(o, p.hinge_radial.tangent);
        o.push_back('}');
    }
    if (p.stiffness_profile.present) {
        const StiffnessProfile& sp = p.stiffness_profile;
        o += ",\"stiffness_profile\":{\"k_root\":";
        put_f(o, sp.k_root);
        o += ",\"k_mid\":";
        put_f(o, sp.k_mid);
        o += ",\"k_curl\":";
        put_f(o, sp.k_curl);
        o += ",\"curl_lo\":";
        put_f(o, sp.curl_lo);
        o += ",\"curl_hi\":";
        put_f(o, sp.curl_hi);
        if (sp.ref_seg_length > 0.0f) {
            o += ",\"ref_seg_length\":";
            put_f(o, sp.ref_seg_length);
        }
        o.push_back('}');
    }
    if (p.collision_margin > 0.0f) {
        o += ",\"collision_margin\":";
        put_f(o, p.collision_margin);
    }
    if (p.auto_orient_ref) o += ",\"auto_orient_ref\":1";
    if (!p.auto_root_exit) o += ",\"auto_root_exit\":0";
    if (!p.build_hinge_yield) o += ",\"build_hinge_yield\":0";
    o.push_back('}');
}

}  // namespace

void export_preset_set(const PresetSet& set, std::string& out) {
    out = "{\"schema_version\":1,\"presets\":[";
    for (size_t i = 0; i < set.presets.size(); ++i) {
        if (i) out.push_back(',');
        export_one(out, set.presets[i]);
    }
    out += "]}";
}

}  // namespace miyura_rig
