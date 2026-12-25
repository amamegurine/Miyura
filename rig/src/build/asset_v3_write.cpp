// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

#include "build/asset_v3.h"
#include "build/asset_v3_io.h"
#include "build/build.h"
#include "schema/ext_registry.h"

namespace miyura_rig {

namespace {


void put_fields(Out& o, const void* obj, const AssetFieldTable& t) {
    const unsigned char* base = static_cast<const unsigned char*>(obj);
    for (uint32_t k = 0; k < t.count; ++k) {
        const AssetField& fd = t.fields[k];
        if (fd.with_flag != 0u) {
            uint32_t flags;
            std::memcpy(&flags, base + fd.flags_at, 4);
            if ((flags & fd.with_flag) == 0u) continue;
        }
        o.key(fd.name);
        const unsigned char* p = base + fd.offset;
        if (fd.count > 1) o.open('[');
        for (uint32_t j = 0; j < fd.count; ++j) {
            if (fd.count > 1) o.sep();
            switch (fd.kind) {
                case AF_F32: { float v; std::memcpy(&v, p + 4u * j, 4); o.f(v); break; }
                case AF_U32: { uint32_t v; std::memcpy(&v, p + 4u * j, 4); o.u(v); break; }
                case AF_I32: { int32_t v; std::memcpy(&v, p + 4u * j, 4); o.i(v); break; }
                default: { uint64_t v; std::memcpy(&v, p + 8u * j, 8); o.u(v); break; }
            }
        }
        if (fd.count > 1) o.close(']');
    }
}

void put_overrides(Out& o, const std::vector<MiyuraColliderOverride>& ov) {
    o.key("collider_overrides");
    o.open('[');
    for (const MiyuraColliderOverride& x : ov) {
        o.element();
        o.open('{');
        put_fields(o, &x, asset_override_fields());
        if (x.flags & MIYURA_COLL_OVR_COLUMN) o.kv_u("column", x.column);
        o.close('}');
    }
    o.close(']');
}

}  // namespace

void write_head(Out& o, const Context& c, const BuiltModel& m, const MiyuraDigestSet& dg, bool compact) {
    const bool from_asset = c.asset_mode;
    o.open('{');
    o.kv_str("schema", MIYURA_RIG_SCHEMA_ASSET_V3);

    // ---- metadata
    o.key("metadata");
    o.open('{');
    o.key("created_abi");
    o.open('{');
    o.kv_u("major", from_asset ? c.asset.created_abi[0] : MIYURA_ABI_MAJOR);
    o.kv_u("minor", from_asset ? c.asset.created_abi[1] : MIYURA_ABI_MINOR);
    o.close('}');
    o.key("rig_abi");
    o.open('{');
    o.kv_u("major", from_asset ? c.asset.rig_abi[0] : MIYURA_RIG_ABI_MAJOR);
    o.kv_u("minor", from_asset ? c.asset.rig_abi[1] : MIYURA_RIG_ABI_MINOR);
    o.kv_u("patch", from_asset ? c.asset.rig_abi[2] : MIYURA_RIG_PATCH);
    o.close('}');
    o.kv_u("profile_version", MIYURA_PROFILE_VERSION_3);
    o.key("extensions");
    o.open('[');
    for (const BuiltModel::ExtBlock& e : m.ext) {
        o.element();
        o.open('{');
        o.kv_u("extension_id", e.id);
        o.kv_u("version", e.version);
        std::vector<uint8_t> bytes(e.words.size() * 4u);
        for (size_t w = 0; w < e.words.size(); ++w)
            for (int k = 0; k < 4; ++k) bytes[w * 4u + static_cast<size_t>(k)] = static_cast<uint8_t>(e.words[w] >> (8 * k));
        o.kv_str("params", compact ? std::string() : hex_bytes(bytes.data(), bytes.size()));
        o.close('}');
    }
    o.close(']');
    o.key("digests");
    o.open('{');
    o.kv_str("topology", hex_bytes(dg.topology, 32));
    o.kv_str("config", hex_bytes(dg.config, 32));
    o.kv_str("params", hex_bytes(dg.params, 32));
    o.close('}');
    o.key("migration_history");
    o.open('[');
    for (const AssetMigration& g : c.asset.migrations) {
        o.element();
        o.open('{');
        o.kv_str("from_schema", g.from_schema);
        o.kv_u("from_profile", g.from_profile);
        o.kv_str("tool", g.tool);
        o.kv_str("date", g.date);
        o.kv_str("report_digest", g.report_digest);
        o.close('}');
    }
    o.close(']');
    o.close('}');

    // ---- coordinate system (authority space), float encoding, bone table
    o.key("coordinate_system");
    o.open('{');
    o.kv_str("handedness", "right");
    o.kv_str("up_axis", "+Y");
    o.kv_str("bone_axis", "+X");
    o.kv_str("unit", "meter");
    o.close('}');
    o.kv_str("float_encoding", o.hex ? "hex_f32" : "decimal_shortest");
}

bool asset_v3_export(const Context& c, uint32_t flags, std::string& text, Error& err) {
    err = Error();
    if (!c.built || !c.has_skel) {
        err.code = CODE_WRONG_STATE;
        err.object_kind = OBJ_MODEL;
        return false;
    }
    const BuiltModel& m = c.model;
    const bool from_asset = c.asset_mode;

    // ---- bone table: every bone a slot or an output row uses; the asset's own order in asset mode
    std::vector<uint32_t> host;  // bone id -> host bone
    if (from_asset) {
        for (const AssetBone& b : c.asset.bones) host.push_back(b.host);
    } else {
        std::vector<uint8_t> used(c.skel.bones.size(), 0u);
        for (uint32_t b : m.root_slot_bone) used[b] = 1u;
        for (uint32_t b : m.collider_slot_bone)
            if (b != kNoBone) used[b] = 1u;
        for (const OutRow& r : m.out_rows) used[r.bone] = 1u;
        for (uint32_t b = 0; b < used.size(); ++b)
            if (used[b]) host.push_back(b);
    }
    std::vector<int64_t> id_of(c.skel.bones.size(), -1);
    for (size_t k = 0; k < host.size(); ++k) id_of[host[k]] = static_cast<int64_t>(k);
    auto id = [&](uint32_t b) -> int64_t { return b == kNoBone ? -1 : id_of[b]; };

    MiyuraDigestSet dg;
    if (!asset_model_digests(m, dg, err)) return false;
    MiyuraModelDesc desc;
    fill_model_desc(m, 0u, nullptr, desc);

    Out o;
    o.hex = from_asset ? c.asset.float_encoding == 1u : (flags & MIYURA_RIG_ASSET_EXPORT_HEX_F32) != 0u;
    o.s.reserve(1u << 16);
    write_head(o, c, m, dg, false);
    o.key("bone_table");
    o.open('[');
    for (size_t k = 0; k < host.size(); ++k) {
        o.element();
        o.open('{');
        o.kv_u("bone_id", k);
        o.kv_str("name", from_asset ? c.asset.bones[k].name : c.skel.bones[host[k]].name);
        o.close('}');
    }
    o.close(']');

    // ---- model: the core profile-3 descriptors
    o.key("model");
    o.open('{');
    o.kv_u("flags", desc.flags);
    o.kv_u("warmup_steps_default", desc.warmup_steps_default);
    o.key("gravity_mps2");
    o.floats(desc.gravity_mps2, 3);
    o.kv_u("root_transform_slot_count", desc.root_transform_slot_count);
    o.kv_u("collider_transform_slot_count", desc.collider_transform_slot_count);
    o.key("chains");
    o.open('[');
    for (size_t i = 0; i < m.core_chains.size(); ++i) {
        o.element();
        o.open('{');
        put_fields(o, &m.core_chains[i], asset_chain_fields());
        o.key("nodes");
        o.open('[');
        for (const MiyuraChainNodeDesc& n : m.core_nodes[i]) {
            o.element();
            o.open('{');
            put_fields(o, &n, asset_node_fields());
            o.close('}');
        }
        o.close(']');
        put_overrides(o, m.bodies[i].overrides);
        o.close('}');
    }
    o.close(']');
    o.key("sheets");
    o.open('[');
    for (size_t s = 0; s < m.core_sheets.size(); ++s) {
        o.element();
        o.open('{');
        put_fields(o, &m.core_sheets[s], asset_sheet_fields());
        o.key("rest_positions");
        o.floats(m.sheet_rest[s].data(), m.sheet_rest[s].size());
        o.key("node_flags");
        o.open('[');
        for (uint32_t v : m.sheet_node_flags[s]) {
            o.element();
            o.u(v);
        }
        o.close(']');
        o.key("column_attach");
        o.open('[');
        if (s < m.sheet_col_attach.size())
            for (const MiyuraSheetColumnAttach& a : m.sheet_col_attach[s]) {
                o.element();
                o.open('{');
                put_fields(o, &a, asset_attach_fields());
                o.close('}');
            }
        o.close(']');
        put_overrides(o, m.bodies[m.chain_count + s].overrides);
        o.close('}');
    }
    o.close(']');
    o.key("colliders");
    o.open('[');
    for (const MiyuraColliderDesc& k : m.core_colliders) {
        o.element();
        o.open('{');
        put_fields(o, &k, asset_collider_fields());
        o.close('}');
    }
    o.close(']');
    o.close('}');

    // ---- editor.miyura_rig (format 2, full form): the binding
    o.key("editor");
    o.open('{');
    o.key("miyura_rig");
    o.open('{');
    o.kv_u("format", 2);
    o.kv_str("form", "full");
    o.key("bones");  // rest geometry per bone id (authority), checked against the host skeleton on load
    o.open('[');
    for (size_t k = 0; k < host.size(); ++k) {
        o.element();
        o.open('{');
        o.key("rest");
        o.floats(from_asset ? c.asset.bones[k].rest : c.skel.bones[host[k]].rest, 16);
        o.key("tail");
        o.floats(from_asset ? c.asset.bones[k].tail : c.skel.bones[host[k]].tail, 3);
        o.close('}');
    }
    o.close(']');
    o.key("root_slots");
    o.open('[');
    for (uint32_t b : m.root_slot_bone) {
        o.element();
        o.i(id(b));
    }
    o.close(']');
    o.key("collider_slots");
    o.open('[');
    for (uint32_t b : m.collider_slot_bone) {
        o.element();
        o.i(id(b));
    }
    o.close(']');
    o.key("collider_slot_offsets");
    o.open('[');
    for (size_t k = 0; k < m.collider_slot_has_off.size(); ++k) {
        if (!m.collider_slot_has_off[k]) continue;
        o.element();
        o.open('{');
        o.kv_u("slot", k);
        o.key("matrix");
        o.floats(&m.collider_slot_off[k * 16u], 16);
        o.close('}');
    }
    o.close(']');
    o.key("outputs");  // binary64 frames: always decimal
    o.open('[');
    for (const OutRow& r : m.out_rows) {
        o.element();
        o.open('{');
        o.kv_i("bone", id(r.bone));
        o.kv_u("body_kind", r.body_kind);
        o.kv_u("body_index", r.body_index);
        o.kv_u("node_index", r.node_index);
        o.kv_i("parent_row", r.parent_row);
        o.kv_i("anchor_slot", r.anchor_slot);
        o.key("n2b");
        o.doubles(r.n2b, 16);
        o.key("rest_local");
        o.doubles(r.rest_local, 16);
        o.close('}');
    }
    o.close(']');
    // the edit state: the compact form's recipe, so the asset can go back to an editable context.
    // Left out with NO_SOURCES; an asset-mode re-export writes back the recipe it read.
    if ((flags & MIYURA_RIG_ASSET_EXPORT_NO_SOURCES) == 0u) {
        std::string recipe;
        if (from_asset) {
            recipe = c.asset.edit_recipe;
        } else {
            std::string compact;
            Error ce;
            json::Value cd;
            if (asset_v3_export_compact(c, flags & MIYURA_RIG_ASSET_EXPORT_HEX_F32, compact, ce) &&
                json::parse(compact.data(), compact.size(), cd, ce)) {
                const json::Value* e = cd.find("editor");
                const json::Value* mr = e ? e->find("miyura_rig") : nullptr;
                const size_t n = mr ? json_value_extent(compact.data(), compact.size(), mr->offset) : 0u;
                if (n) recipe.assign(compact.data() + mr->offset, n);
            }
        }
        if (!recipe.empty()) {
            o.key("recipe");
            o.s += recipe;
        }
    }
    o.close('}');
    o.close('}');
    o.close('}');
    o.s += '\n';
    text = std::move(o.s);
    return true;
}

}  // namespace miyura_rig
