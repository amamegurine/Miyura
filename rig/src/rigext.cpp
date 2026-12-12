// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 扩展注册表汇总与通用辅助（实例级设置、启用集合、预设库热字段表生成）。
#include "rigext.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "documents.h"
#include "rigmodel.h"

namespace miyura_rig {

namespace {

const ExtDesc* const kItems[] = {&kExtX1, &kExtX2, &kExtX3, &kExtX4,  &kExtX5,  &kExtX6,
                                 &kExtX7, &kExtX8, &kExtX9, &kExtX10, &kExtX11, &kExtX12};
const ExtRegistry kRegistry = {kItems, 12};

bool fail(Error& e, uint32_t code) {
    e = Error();
    e.code = code;
    return false;
}

const ExtFieldDesc* find_field(const ExtDesc& d, std::string_view name, uint32_t& idx) {
    for (uint32_t i = 0; i < d.field_count; ++i)
        if (name == d.fields[i].name) {
            idx = i;
            return &d.fields[i];
        }
    return nullptr;
}

}  // namespace

const ExtRegistry& default_registry() { return kRegistry; }

const ExtDesc* ExtRegistry::find_id(uint32_t id) const {
    for (uint32_t i = 0; i < count; ++i)
        if (items[i]->id == id) return items[i];
    return nullptr;
}

const ExtDesc* ExtRegistry::find_key(std::string_view key) const {
    for (uint32_t i = 0; i < count; ++i)
        if (key == items[i]->key) return items[i];
    return nullptr;
}

bool curve_all_equal(const Curve& c, float v) {
    if (c.is_constant) return c.value == v;
    for (const KeyPoint& k : c.keys)
        if (k.v != v) return false;
    return true;
}

// ------------------------------------------------------------------ 实例级设置
bool ext_set_instance_field(ExtInstanceSettings& s, const ExtRegistry& reg, uint32_t ext_id, std::string_view name,
                            const float* values, uint32_t count, Error& err) {
    const ExtDesc* d = reg.find_id(ext_id);
    if (!d) return fail(err, CODE_NOT_FOUND);
    if (!d->wired) return fail(err, CODE_EXT_NOT_IMPLEMENTED);
    uint32_t idx = 0;
    const ExtFieldDesc* f = find_field(*d, name, idx);
    if (!f || f->kind != ExtFieldKind::Instance) return fail(err, CODE_NOT_FOUND);
    if (!values || count != f->comps) return fail(err, CODE_TYPE_MISMATCH);
    for (uint32_t i = 0; i < count; ++i) {
        const float x = values[i];
        if (!std::isfinite(x)) return fail(err, CODE_OUT_OF_RANGE);
        if (f->has_lo && !(x >= f->lo)) return fail(err, CODE_OUT_OF_RANGE);
        if (f->has_hi && !(x <= f->hi)) return fail(err, CODE_OUT_OF_RANGE);
        if (f->is_integer && !(x == std::floor(x))) return fail(err, CODE_TYPE_MISMATCH);
        if (f->reject_neg_zero && x == 0.0f && std::signbit(x)) return fail(err, CODE_OUT_OF_RANGE);
    }
    std::vector<ExtFieldValue>& fv = s.fields[d->id - 1];
    if (fv.size() < d->field_count) fv.resize(d->field_count);
    fv[idx].present = true;
    for (uint32_t i = 0; i < count; ++i) fv[idx].v[i] = values[i];
    return true;
}

bool ext_get_instance_field(const ExtInstanceSettings& s, const ExtRegistry& reg, uint32_t ext_id,
                            std::string_view name, float* out, uint32_t cap, uint32_t* count, Error& err) {
    const ExtDesc* d = reg.find_id(ext_id);
    if (!d) return fail(err, CODE_NOT_FOUND);
    if (!d->wired) return fail(err, CODE_EXT_NOT_IMPLEMENTED);
    uint32_t idx = 0;
    const ExtFieldDesc* f = find_field(*d, name, idx);
    if (!f || f->kind != ExtFieldKind::Instance) return fail(err, CODE_NOT_FOUND);
    if (count) *count = f->comps;
    if (!out || cap < f->comps) return fail(err, CODE_LIMIT_EXCEEDED);
    const std::vector<ExtFieldValue>& fv = s.fields[d->id - 1];
    const bool set = idx < fv.size() && fv[idx].present;
    for (uint32_t i = 0; i < f->comps; ++i) out[i] = set ? fv[idx].v[i] : f->neutral[i];
    return true;
}

bool ext_set_enabled(ExtInstanceSettings& s, const ExtRegistry& reg, uint32_t ext_id, bool enabled, Error& err) {
    const ExtDesc* d = reg.find_id(ext_id);
    if (!d) return fail(err, CODE_NOT_FOUND);
    if (!d->wired) return fail(err, CODE_EXT_NOT_IMPLEMENTED);
    s.enable[d->id - 1] = enabled;
    return true;
}

// ------------------------------------------------------------------ 构建上下文
uint32_t ExtBuildCtx::bone_id(uint32_t skeleton_bone) const {
    if (!collision_bones) return 0xFFFFFFFFu;
    auto it = std::lower_bound(collision_bones->begin(), collision_bones->end(), skeleton_bone);
    if (it == collision_bones->end() || *it != skeleton_bone) return 0xFFFFFFFFu;
    return static_cast<uint32_t>(it - collision_bones->begin());
}

const ExtFieldValue* ExtBuildCtx::chain_field(uint32_t model_chain, const ExtDesc& ext, uint32_t field_idx) const {
    if (model_chain >= chains.size() || !chains[model_chain].preset) return nullptr;
    const PresetExt& pe = chains[model_chain].preset->ext[ext.id - 1];
    if (!pe.present) {  // [T6] 预设未显式配置该扩展：取构建期自动值
        const std::vector<ExtFieldValue>& af = chains[model_chain].auto_fields[ext.id - 1];
        return field_idx < af.size() && af[field_idx].present ? &af[field_idx] : nullptr;
    }
    if (field_idx >= pe.fields.size() || !pe.fields[field_idx].present) return nullptr;
    return &pe.fields[field_idx];
}

bool ExtBuildCtx::instance_field(const ExtDesc& ext, uint32_t field_idx, float out[4]) const {
    const ExtFieldDesc& f = ext.fields[field_idx];
    const std::vector<ExtFieldValue>* fv = inst ? &inst->fields[ext.id - 1] : nullptr;
    const bool set = fv && field_idx < fv->size() && (*fv)[field_idx].present;
    const std::vector<ExtFieldValue>& av = auto_inst[ext.id - 1];  // [T6]
    const bool autov = !set && field_idx < av.size() && av[field_idx].present;
    const ExtFieldValue* src = set ? &(*fv)[field_idx] : (autov ? &av[field_idx] : nullptr);
    for (uint32_t i = 0; i < 4; ++i) out[i] = src ? src->v[i] : f.neutral[i];
    return set;
}

bool ExtBuildCtx::sample_node_field(uint32_t model_chain, const ExtDesc& ext, uint32_t field_idx, float* out,
                                    Error& err) const {
    const ExtChainInfo& ci = chains[model_chain];
    const ExtFieldValue* v = chain_field(model_chain, ext, field_idx);
    if (!v) {
        for (uint32_t i = 0; i < ci.node_count; ++i) out[i] = ext.fields[field_idx].neutral[0];
        return true;
    }
    return sample_curve(v->curve, ci.node_count, by_arc ? ci.seg.data() : nullptr, out, err);
}

void ext_enabled_set(const ExtBuildCtx& c, std::vector<const ExtDesc*>& out) {
    out.clear();
    for (uint32_t i = 0; i < c.reg->count; ++i) {
        const ExtDesc* d = c.reg->items[i];
        if (!d->wired) continue;
        const bool forced = c.inst && c.inst->enable[d->id - 1];
        if (forced || (d->non_neutral && d->non_neutral(c))) out.push_back(d);
    }
}

void make_extension_table(const ExtRegistry& reg, ExtensionTable& out) {
    out = ExtensionTable();
    for (uint32_t i = 0; i < reg.count; ++i) {
        const ExtDesc* d = reg.items[i];
        if (!d->wired) continue;
        ExtensionSpec spec;
        spec.extension_id = d->id;
        spec.version = d->version;
        for (uint32_t k = 0; k < d->field_count; ++k) {
            const ExtFieldDesc& f = d->fields[k];
            if (!f.s8a_listed) continue;
            ExtensionField ef;
            ef.name = f.name;
            ef.type = f.is_integer ? ParamType::Uint32 : (f.comps > 1 ? ParamType::FloatVec : ParamType::Float);
            ef.count = f.comps;
            ef.has_min = f.has_lo;
            ef.has_max = f.has_hi;
            ef.min = f.lo;
            ef.max = f.hi;
            ef.reject_neg_zero = f.reject_neg_zero;
            spec.fields.push_back(std::move(ef));
        }
        if (!spec.fields.empty()) out.specs.push_back(std::move(spec));
    }
}

}  // namespace miyura_rig
