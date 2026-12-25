// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "build/asset_v3.h"
#include "build/asset_v3_io.h"
#include "build/build.h"
#include "schema/ext_registry.h"
#include "text/schema.h"

namespace miyura_rig {

namespace {

constexpr size_t kMaxNodes = 4096;
constexpr size_t kMaxOutputs = 1u << 20;


}  // namespace

bool asset_v3_load(Context& c, const json::Value& doc, const char* src, size_t len,
                   const MiyuraRigAssetImportOptions& opt, Error& err) {
    err = Error();
    Rd r(err, src, len);
    Schema& sc = r.sc;
    if (!sc.object(doc)) return false;
    // full form: host convention and skeleton; compact form: the host convention (its own bones without a skeleton)
    if (!c.has_conv || (!c.has_skel && doc.find("model") != nullptr)) {
        err.code = CODE_WRONG_STATE;
        err.object_kind = OBJ_MODEL;
        return false;
    }
    if (!r.keys(doc, nullptr, {"schema", "metadata", "coordinate_system", "float_encoding", "bone_table", "model",
                               "editor", "user_data"}))
        return false;
    AssetState st;
    uint32_t info_flags = MIYURA_RIG_ASSET_INFO_BINDING;
    const bool compact = doc.find("model") == nullptr;  // no model, a rebuild recipe

    // ---- float encoding first: every float below depends on it
    {
        const json::Value* v = r.field(doc, "float_encoding");
        if (!v) return false;
        sc.push("float_encoding");
        std::string s;
        if (!sc.string(*v, s, 32, true)) return false;
        if (s == "hex_f32") st.float_encoding = 1u;
        else if (s != "decimal_shortest") return sc.fail(CODE_BAD_ENUM, v);
        sc.pop();
        r.hex = st.float_encoding == 1u;
    }

    // ---- metadata
    BuiltModel m;
    std::string want_digest[3];
    {
        const json::Value* md = r.field(doc, "metadata");
        if (!md) return false;
        sc.push("metadata");
        if (!sc.object(*md) || !r.keys(*md, nullptr, {"created_abi", "rig_abi", "profile_version", "extensions", "digests",
                                                       "migration_history", "import_provenance"}))
            return false;
        // created_abi: the core major must match, the minor must not be newer
        const json::Value* v = r.field(*md, "created_abi");
        if (!v) return false;
        sc.push("created_abi");
        if (!sc.object(*v) || !r.keys(*v, nullptr, {"major", "minor"})) return false;
        const json::Value* a = r.field(*v, "major");
        const json::Value* b = r.field(*v, "minor");
        if (!a || !b) return false;
        sc.push("major");
        if (!r.u32(*a, st.created_abi[0])) return false;
        if (st.created_abi[0] != MIYURA_ABI_MAJOR) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, a);
        sc.pop();
        sc.push("minor");
        if (!r.u32(*b, st.created_abi[1])) return false;
        if (st.created_abi[1] > MIYURA_ABI_MINOR) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, b);
        sc.pop();
        sc.pop();
        // rig_abi: recorded, written back on re-export
        if (!(v = r.field(*md, "rig_abi"))) return false;
        sc.push("rig_abi");
        if (!sc.object(*v) || !r.keys(*v, nullptr, {"major", "minor", "patch"})) return false;
        const char* rk[3] = {"major", "minor", "patch"};
        for (int k = 0; k < 3; ++k) {
            const json::Value* x = r.field(*v, rk[k]);
            if (!x) return false;
            sc.push(rk[k]);
            if (!r.u32(*x, st.rig_abi[k])) return false;
            sc.pop();
        }
        sc.pop();
        if (!(v = r.field(*md, "profile_version"))) return false;
        sc.push("profile_version");
        uint32_t prof = 0;
        if (!r.u32(*v, prof)) return false;
        if (prof != MIYURA_PROFILE_VERSION_3) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, v);
        sc.pop();
        // extensions: ascending ids, each one the rig configures at its version, flat blocks in lowercase hex
        if (!(v = r.field(*md, "extensions"))) return false;
        sc.push("extensions");
        if (!sc.array(*v)) return false;
        if (v->arr.size() > kRigExtCount) return sc.fail(CODE_LIMIT_EXCEEDED, v);
        for (size_t i = 0; i < v->arr.size(); ++i) {
            const json::Value& e = v->arr[i];
            sc.push_index(i);
            if (!sc.object(e) || !r.keys(e, nullptr, {"extension_id", "version", "params"})) return false;
            BuiltModel::ExtBlock blk;
            const json::Value* x = r.field(e, "extension_id");
            if (!x) return false;
            sc.push("extension_id");
            if (!r.u32(*x, blk.id)) return false;
            if (!m.ext.empty() && blk.id == m.ext.back().id) return sc.fail(CODE_DUPLICATE_NAME, x);
            if (!m.ext.empty() && blk.id < m.ext.back().id) return sc.fail(CODE_OUT_OF_RANGE, x);
            const int32_t reg = ext_index_of_id(blk.id);
            if (reg < 0) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, x);
            blk.reg = static_cast<uint32_t>(reg);
            sc.pop();
            if (!(x = r.field(e, "version"))) return false;
            sc.push("version");
            if (!r.u32(*x, blk.version)) return false;
            if (blk.version != ext_def(blk.reg).version) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, x);
            sc.pop();
            if (!(x = r.field(e, "params"))) return false;
            sc.push("params");
            std::string h;
            if (!sc.string(*x, h, size_t(8) << 20, false)) return false;
            // full form: the block in hex; compact form: "" (the recipe rebuilds the block)
            if (compact ? !h.empty() : (h.empty() || h.size() % 8u != 0u || !lower_hex(h))) return sc.fail(CODE_BAD_PATTERN, x);
            blk.words.assign(h.size() / 8u, 0u);
            for (size_t w = 0; w < blk.words.size(); ++w)
                for (size_t k = 0; k < 4; ++k) {
                    const uint32_t byte = static_cast<uint32_t>(nib(h[w * 8 + k * 2]) << 4 | nib(h[w * 8 + k * 2 + 1]));
                    blk.words[w] |= byte << (8u * k);
                }
            sc.pop();
            m.ext.push_back(std::move(blk));
            sc.pop();
        }
        sc.pop();
        // digests
        if (!(v = r.field(*md, "digests"))) return false;
        sc.push("digests");
        if (!sc.object(*v) || !r.keys(*v, nullptr, {"topology", "config", "params"})) return false;
        const char* dk[3] = {"topology", "config", "params"};
        for (int k = 0; k < 3; ++k) {
            const json::Value* x = r.field(*v, dk[k]);
            if (!x) return false;
            sc.push(dk[k]);
            if (!sc.string(*x, want_digest[k], 64, true)) return false;
            if (want_digest[k].size() != 64u || !lower_hex(want_digest[k])) return sc.fail(CODE_BAD_PATTERN, x);
            sc.pop();
        }
        sc.pop();
        // migration history, kept for a re-export
        if (!(v = r.field(*md, "migration_history"))) return false;
        sc.push("migration_history");
        if (!sc.array(*v)) return false;
        for (size_t i = 0; i < v->arr.size(); ++i) {
            const json::Value& e = v->arr[i];
            sc.push_index(i);
            if (!sc.object(e) || !r.keys(e, nullptr, {"from_schema", "from_profile", "tool", "date", "report_digest"}))
                return false;
            AssetMigration g;
            std::string* ss[4] = {&g.from_schema, &g.tool, &g.date, &g.report_digest};
            const char* sk[4] = {"from_schema", "tool", "date", "report_digest"};
            for (int k = 0; k < 4; ++k) {
                const json::Value* x = r.field(e, sk[k]);
                if (!x) return false;
                sc.push(sk[k]);
                if (!sc.string(*x, *ss[k], 256, false)) return false;
                sc.pop();
            }
            const json::Value* x = r.field(e, "from_profile");
            if (!x) return false;
            sc.push("from_profile");
            if (!r.u32(*x, g.from_profile)) return false;
            sc.pop();
            st.migrations.push_back(std::move(g));
            sc.pop();
        }
        if (!st.migrations.empty()) info_flags |= MIYURA_RIG_ASSET_INFO_MIGRATED;
        sc.pop();
        if ((v = md->find("import_provenance")) != nullptr) {
            sc.push("import_provenance");
            if (!sc.object(*v)) return false;
            sc.pop();
            info_flags |= MIYURA_RIG_ASSET_INFO_DROPPED_FREE_DATA;
        }
        sc.pop();
    }

    // ---- coordinate system: the authority space
    {
        const json::Value* v = r.field(doc, "coordinate_system");
        if (!v) return false;
        sc.push("coordinate_system");
        if (!sc.object(*v) || !r.keys(*v, nullptr, {"handedness", "up_axis", "bone_axis", "unit"})) return false;
        if (!want_string(r, *v, "handedness", "right") || !want_string(r, *v, "up_axis", "+Y") ||
            !want_string(r, *v, "bone_axis", "+X") || !want_string(r, *v, "unit", "meter"))
            return false;
        sc.pop();
    }

    // ---- bone table: ids 0..K-1 in order, bound to the host skeleton by name (bind_asset_bones)
    uint32_t by_key = 0;
    {
        const json::Value* v = r.field(doc, "bone_table");
        if (!v) return false;
        sc.push("bone_table");
        if (!sc.array(*v)) return false;
        if (v->arr.size() > c.skel.bones.size()) return sc.fail(CODE_ASSET_BONE_NOT_FOUND, v);
        std::vector<std::string> names;
        std::vector<const json::Value*> name_at;
        for (size_t i = 0; i < v->arr.size(); ++i) {
            const json::Value& e = v->arr[i];
            sc.push_index(i);
            if (!sc.object(e) || !r.keys(e, nullptr, {"bone_id", "name"})) return false;
            const json::Value* x = r.field(e, "bone_id");
            if (!x) return false;
            sc.push("bone_id");
            uint32_t idv = 0;
            if (!r.u32(*x, idv)) return false;
            if (idv != i) return sc.fail(CODE_BAD_INDEX, x);
            sc.pop();
            if (!(x = r.field(e, "name"))) return false;
            sc.push("name");
            AssetBone ab;
            if (!sc.string(*x, ab.name, MIYURA_RIG_MAX_NAME_BYTES, true)) return false;
            names.push_back(ab.name);
            name_at.push_back(x);
            sc.pop();
            st.bones.push_back(std::move(ab));  // the asset's name stays: a re-export writes it
            sc.pop();
        }
        BoneBinding bind;
        if (const uint32_t code = bind_asset_bones(c.skel, names, bind)) {
            err.bone_name = names[bind.failed];
            err.bone_index = bind.host_bone;
            sc.push_index(bind.failed);
            sc.push("name");
            return sc.fail(code, name_at[bind.failed]);
        }
        for (size_t i = 0; i < names.size(); ++i) st.bones[i].host = bind.host[i];
        by_key = bind.by_key;
        sc.pop();
    }
    const size_t K = st.bones.size();

    // ---- model
    const json::Value* mv = doc.find("model");
    if (compact) {
        if (K != 0u) {  // the compact form has no bone ids to bind: bone_table is []
            err.code = CODE_OUT_OF_RANGE;
            err.path = "/bone_table";
            return false;
        }
        return asset_v3_load_compact(c, doc, r, st, m.ext, want_digest, info_flags, opt, err);
    }
    uint32_t n_root = 0, n_coll = 0;
    {
        sc.push("model");
        if (!sc.object(*mv) || !r.keys(*mv, nullptr, {"flags", "warmup_steps_default", "gravity_mps2",
                                                      "root_transform_slot_count", "collider_transform_slot_count",
                                                      "chains", "sheets", "colliders"}))
            return false;
        const json::Value* v;
        uint32_t flags = 0, warm = 0;
        if (!(v = r.field(*mv, "flags"))) return false;
        sc.push("flags");
        if (!r.u32(*v, flags)) return false;
        if (flags != 0u) return sc.fail(CODE_OUT_OF_RANGE, v);
        sc.pop();
        if (!(v = r.field(*mv, "warmup_steps_default"))) return false;
        sc.push("warmup_steps_default");
        if (!r.u32(*v, warm)) return false;
        if (warm != 0u) return sc.fail(CODE_OUT_OF_RANGE, v);  // the session config supplies warm-up
        sc.pop();
        if (!(v = r.field(*mv, "gravity_mps2"))) return false;
        sc.push("gravity_mps2");
        if (!r.floats(*v, m.gravity_f, 3)) return false;
        m.has_gravity_f = true;
        sc.pop();
        if (!(v = r.field(*mv, "root_transform_slot_count"))) return false;
        sc.push("root_transform_slot_count");
        if (!r.u32(*v, n_root)) return false;
        sc.pop();
        if (!(v = r.field(*mv, "collider_transform_slot_count"))) return false;
        sc.push("collider_transform_slot_count");
        if (!r.u32(*v, n_coll)) return false;
        sc.pop();
        // chains
        if (!(v = r.field(*mv, "chains"))) return false;
        sc.push("chains");
        if (!sc.array(*v)) return false;
        if (v->arr.size() > MIYURA_MAX_CHAINS) return sc.fail(CODE_LIMIT_EXCEEDED, v);
        for (size_t i = 0; i < v->arr.size(); ++i) {
            const json::Value& e = v->arr[i];
            sc.push_index(i);
            if (!sc.object(e) || !r.keys(e, &asset_chain_fields(), {"nodes", "collider_overrides"})) return false;
            MiyuraChainDesc d{};
            d.struct_size = sizeof d;
            if (!r.fields(e, asset_chain_fields(), &d)) return false;
            const json::Value* nv = r.field(e, "nodes");
            if (!nv) return false;
            sc.push("nodes");
            if (!sc.array(*nv)) return false;
            if (nv->arr.size() < 2u || nv->arr.size() > kMaxNodes) return sc.fail(CODE_BAD_NODE_COUNT, nv);
            std::vector<MiyuraChainNodeDesc> nodes(nv->arr.size(), MiyuraChainNodeDesc{});
            for (size_t k = 0; k < nodes.size(); ++k) {
                sc.push_index(k);
                if (!sc.object(nv->arr[k]) || !r.keys(nv->arr[k], &asset_node_fields(), {})) return false;
                nodes[k].struct_size = sizeof(MiyuraChainNodeDesc);
                if (!r.fields(nv->arr[k], asset_node_fields(), &nodes[k])) return false;
                sc.pop();
            }
            sc.pop();
            BuiltBody body;
            body.kind = MIYURA_BODY_KIND_CHAIN;
            body.rows = static_cast<uint32_t>(nodes.size());
            body.root_slot = d.root_transform_slot;
            body.layer_mask = d.collision_layer_mask;
            if (!r.overrides(e, body.overrides)) return false;
            d.node_count = body.rows;
            m.core_chains.push_back(d);
            m.core_nodes.push_back(std::move(nodes));
            m.total_chain_nodes += body.rows;
            m.bodies.push_back(std::move(body));
            sc.pop();
        }
        sc.pop();
        m.chain_count = static_cast<uint32_t>(m.core_chains.size());
        // sheets
        if (!(v = r.field(*mv, "sheets"))) return false;
        sc.push("sheets");
        if (!sc.array(*v)) return false;
        if (v->arr.size() > MIYURA_MAX_SHEETS) return sc.fail(CODE_LIMIT_EXCEEDED, v);
        for (size_t i = 0; i < v->arr.size(); ++i) {
            const json::Value& e = v->arr[i];
            sc.push_index(i);
            if (!sc.object(e) ||
                !r.keys(e, &asset_sheet_fields(), {"rest_positions", "node_flags", "column_attach", "collider_overrides"}))
                return false;
            MiyuraSheetDesc d{};
            d.struct_size = sizeof d;
            if (!r.fields(e, asset_sheet_fields(), &d)) return false;
            const size_t n = static_cast<size_t>(d.row_count) * d.col_count;
            if (d.row_count < 2u || d.col_count < 2u || n > kMaxNodes) return sc.fail(CODE_BAD_NODE_COUNT, &e);
            std::vector<float> rest(n * 3u);
            const json::Value* x = r.field(e, "rest_positions");
            if (!x) return false;
            sc.push("rest_positions");
            if (!r.floats(*x, rest.data(), rest.size())) return false;
            sc.pop();
            if (!(x = r.field(e, "node_flags"))) return false;
            sc.push("node_flags");
            if (!sc.array(*x)) return false;
            if (x->arr.size() != n) return sc.fail(CODE_OUT_OF_RANGE, x);
            std::vector<uint32_t> nf(n);
            for (size_t k = 0; k < n; ++k) {
                sc.push_index(k);
                if (!r.u32(x->arr[k], nf[k])) return false;
                sc.pop();
            }
            sc.pop();
            if (!(x = r.field(e, "column_attach"))) return false;
            sc.push("column_attach");
            if (!sc.array(*x)) return false;
            if (!x->arr.empty() && x->arr.size() != d.col_count) return sc.fail(CODE_OUT_OF_RANGE, x);
            std::vector<MiyuraSheetColumnAttach> att(x->arr.size(), MiyuraSheetColumnAttach{});
            for (size_t k = 0; k < att.size(); ++k) {
                sc.push_index(k);
                if (!sc.object(x->arr[k]) || !r.keys(x->arr[k], &asset_attach_fields(), {})) return false;
                att[k].struct_size = sizeof(MiyuraSheetColumnAttach);
                if (!r.fields(x->arr[k], asset_attach_fields(), &att[k])) return false;
                sc.pop();
            }
            sc.pop();
            BuiltBody body;
            body.kind = MIYURA_BODY_KIND_SHEET;
            body.rows = d.row_count;
            body.cols = d.col_count;
            body.root_slot = d.root_transform_slot;
            body.layer_mask = d.collision_layer_mask;
            if (!r.overrides(e, body.overrides)) return false;
            m.core_sheets.push_back(d);
            m.sheet_rest.push_back(std::move(rest));
            m.sheet_node_flags.push_back(std::move(nf));
            m.sheet_col_attach.push_back(std::move(att));
            m.total_sheet_nodes += static_cast<uint32_t>(n);
            m.bodies.push_back(std::move(body));
            sc.pop();
        }
        sc.pop();
        m.sheet_count = static_cast<uint32_t>(m.core_sheets.size());
        m.sheet_pin.assign(m.sheet_count, std::vector<float>());
        // colliders
        if (!(v = r.field(*mv, "colliders"))) return false;
        sc.push("colliders");
        if (!sc.array(*v)) return false;
        if (v->arr.size() > MIYURA_MAX_COLLIDERS) return sc.fail(CODE_LIMIT_EXCEEDED, v);
        for (size_t i = 0; i < v->arr.size(); ++i) {
            sc.push_index(i);
            if (!sc.object(v->arr[i]) || !r.keys(v->arr[i], &asset_collider_fields(), {})) return false;
            MiyuraColliderDesc d{};
            d.struct_size = sizeof d;
            if (!r.fields(v->arr[i], asset_collider_fields(), &d)) return false;
            m.core_colliders.push_back(d);
            sc.pop();
        }
        sc.pop();
        sc.pop();
    }

    // ---- free data: read, not kept
    if (const json::Value* u = doc.find("user_data")) {
        sc.push("user_data");
        if (!sc.object(*u)) return false;
        sc.pop();
        info_flags |= MIYURA_RIG_ASSET_INFO_DROPPED_FREE_DATA;
    }

    // ---- editor.miyura_rig: the binding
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
        const json::Value* v = r.field(*bd, "format");
        if (!v) return sc.fail(CODE_ASSET_NO_BINDING, bd);
        sc.push("format");
        uint32_t fmt = 0;
        if (!r.u32(*v, fmt)) return false;
        if (fmt != 2u) return sc.fail(CODE_ASSET_NO_BINDING, v);
        sc.pop();
    }
    if (!r.keys(*bd, nullptr, {"format", "form", "bones", "root_slots", "collider_slots", "collider_slot_offsets", "outputs",
                               "recipe"}))
        return false;
    if (!want_string(r, *bd, "form", "full")) return false;
    // the edit state: the compact form's recipe (format 2, form compact), kept as read and written back on re-export
    if (const json::Value* rv = bd->find("recipe")) {
        sc.push("recipe");
        if (!sc.object(*rv)) return false;
        const json::Value* fv = rv->find("format");
        uint32_t rf = 0;
        if (!fv || !r.u32(*fv, rf) || rf != 2u) return sc.fail_key(CODE_ASSET_NO_BINDING, "format", rv);
        if (!want_string(r, *rv, "form", "compact")) return false;
        const size_t n = json_value_extent(src, len, rv->offset);
        if (n == 0u) return sc.fail(CODE_TYPE_MISMATCH, rv);
        st.edit_recipe.assign(src + rv->offset, n);
        info_flags |= MIYURA_RIG_ASSET_INFO_EDIT_STATE;
        sc.pop();
    }
    {
        // bones: the rest geometry per bone id
        const json::Value* v = r.field(*bd, "bones");
        if (!v) return false;
        sc.push("bones");
        if (!sc.array(*v)) return false;
        if (v->arr.size() != K) return sc.fail(CODE_OUT_OF_RANGE, v);
        for (size_t k = 0; k < K; ++k) {
            const json::Value& e = v->arr[k];
            sc.push_index(k);
            if (!sc.object(e) || !r.keys(e, nullptr, {"rest", "tail"})) return false;
            const json::Value* x = r.field(e, "rest");
            if (!x) return false;
            sc.push("rest");
            if (!r.floats(*x, st.bones[k].rest, 16)) return false;
            sc.pop();
            if (!(x = r.field(e, "tail"))) return false;
            sc.push("tail");
            if (!r.floats(*x, st.bones[k].tail, 3)) return false;
            sc.pop();
            sc.pop();
        }
        sc.pop();
        // slots
        auto bone_ids = [&](const char* key, uint32_t n, bool allow_none, std::vector<uint32_t>& out) -> bool {
            const json::Value* a = r.field(*bd, key);
            if (!a) return false;
            sc.push(key);
            if (!sc.array(*a)) return false;
            if (a->arr.size() != n) return sc.fail(CODE_OUT_OF_RANGE, a);
            for (size_t k = 0; k < n; ++k) {
                sc.push_index(k);
                int32_t id = 0;
                if (!r.i32(a->arr[k], id)) return false;
                if (id < (allow_none ? -1 : 0) || id >= static_cast<int32_t>(K)) return sc.fail(CODE_BAD_INDEX, &a->arr[k]);
                out.push_back(id < 0 ? kNoBone : st.bones[static_cast<size_t>(id)].host);
                sc.pop();
            }
            sc.pop();
            return true;
        };
        if (!bone_ids("root_slots", n_root, false, m.root_slot_bone)) return false;
        if (!bone_ids("collider_slots", n_coll, true, m.collider_slot_bone)) return false;
        const json::Value* x = r.field(*bd, "collider_slot_offsets");
        if (!x) return false;
        sc.push("collider_slot_offsets");
        if (!sc.array(*x)) return false;
        if (!x->arr.empty()) {
            m.collider_slot_off.assign(static_cast<size_t>(n_coll) * 16u, 0.0f);
            m.collider_slot_has_off.assign(n_coll, 0u);
        }
        for (size_t k = 0; k < x->arr.size(); ++k) {
            const json::Value& e = x->arr[k];
            sc.push_index(k);
            if (!sc.object(e) || !r.keys(e, nullptr, {"slot", "matrix"})) return false;
            const json::Value* s = r.field(e, "slot");
            if (!s) return false;
            sc.push("slot");
            uint32_t slot = 0;
            if (!r.u32(*s, slot)) return false;
            if (slot >= n_coll || m.collider_slot_has_off[slot]) return sc.fail(CODE_BAD_INDEX, s);
            m.collider_slot_has_off[slot] = 1u;
            sc.pop();
            if (!(s = r.field(e, "matrix"))) return false;
            sc.push("matrix");
            if (!r.floats(*s, &m.collider_slot_off[static_cast<size_t>(slot) * 16u], 16)) return false;
            sc.pop();
            sc.pop();
        }
        sc.pop();
        // output rows
        if (!(x = r.field(*bd, "outputs"))) return false;
        sc.push("outputs");
        if (!sc.array(*x)) return false;
        if (x->arr.size() > kMaxOutputs) return sc.fail(CODE_LIMIT_EXCEEDED, x);
        for (size_t i = 0; i < x->arr.size(); ++i) {
            const json::Value& e = x->arr[i];
            sc.push_index(i);
            if (!sc.object(e) || !r.keys(e, nullptr, {"bone", "body_kind", "body_index", "node_index", "parent_row",
                                                      "anchor_slot", "n2b", "rest_local"}))
                return false;
            OutRow o;
            const json::Value* f;
            int32_t id = 0;
            if (!(f = r.field(e, "bone"))) return false;
            sc.push("bone");
            if (!r.i32(*f, id)) return false;
            if (id < 0 || id >= static_cast<int32_t>(K)) return sc.fail(CODE_BAD_INDEX, f);
            o.bone = st.bones[static_cast<size_t>(id)].host;
            sc.pop();
            if (!(f = r.field(e, "body_kind"))) return false;
            sc.push("body_kind");
            if (!r.u32(*f, o.body_kind)) return false;
            if (o.body_kind != MIYURA_BODY_KIND_CHAIN && o.body_kind != MIYURA_BODY_KIND_SHEET)
                return sc.fail(CODE_BAD_ENUM, f);
            sc.pop();
            if (!(f = r.field(e, "body_index"))) return false;
            sc.push("body_index");
            if (!r.u32(*f, o.body_index)) return false;
            const uint32_t nb = o.body_kind == MIYURA_BODY_KIND_CHAIN ? m.chain_count : m.sheet_count;
            if (o.body_index >= nb) return sc.fail(CODE_BAD_INDEX, f);
            sc.pop();
            if (!(f = r.field(e, "node_index"))) return false;
            sc.push("node_index");
            if (!r.u32(*f, o.node_index)) return false;
            const BuiltBody& body = m.bodies[o.body_kind == MIYURA_BODY_KIND_CHAIN ? o.body_index : m.chain_count + o.body_index];
            if (o.node_index >= body.rows * body.cols) return sc.fail(CODE_BAD_INDEX, f);
            sc.pop();
            if (!(f = r.field(e, "parent_row"))) return false;
            sc.push("parent_row");
            if (!r.i32(*f, o.parent_row)) return false;
            if (o.parent_row < -1 || o.parent_row >= static_cast<int32_t>(i)) return sc.fail(CODE_BAD_INDEX, f);
            // the rows follow the host hierarchy (423)
            if (o.parent_row >= 0 &&
                c.skel.bones[o.bone].parent != static_cast<int32_t>(m.out_rows[static_cast<size_t>(o.parent_row)].bone)) {
                err.bone_name = c.skel.bones[o.bone].name;
                err.bone_index = static_cast<int32_t>(o.bone);
                return sc.fail(CODE_ASSET_TOPOLOGY_MISMATCH, f);
            }
            sc.pop();
            if (!(f = r.field(e, "anchor_slot"))) return false;
            sc.push("anchor_slot");
            if (!r.i32(*f, o.anchor_slot)) return false;
            if (o.anchor_slot < -1 || o.anchor_slot >= static_cast<int32_t>(n_root)) return sc.fail(CODE_BAD_INDEX, f);
            // a row without parent row or anchor writes its rotation against the identity; on a host bone that has a parent
            // (the bone sits below a host bone the asset does not list) the host would read it against that parent (423)
            if (o.parent_row < 0 && o.anchor_slot < 0 && c.skel.bones[o.bone].parent >= 0) {
                err.bone_name = c.skel.bones[o.bone].name;
                err.bone_index = static_cast<int32_t>(o.bone);
                return sc.fail(CODE_ASSET_TOPOLOGY_MISMATCH, f);
            }
            sc.pop();
            if (!(f = r.field(e, "n2b"))) return false;
            sc.push("n2b");
            if (!r.doubles(*f, o.n2b, 16)) return false;
            sc.pop();
            if (!(f = r.field(e, "rest_local"))) return false;
            sc.push("rest_local");
            if (!r.doubles(*f, o.rest_local, 16)) return false;
            sc.pop();
            m.out_rows.push_back(o);
            sc.pop();
        }
        sc.pop();
    }
    sc.pop();
    sc.pop();

    // ---- host rest geometry against the asset's (424)
    MiyuraRigAssetInfo info{};
    info.struct_size = sizeof info;
    double max_dev = 0.0;
    for (size_t k = 0; k < K; ++k) {
        const Bone& h = c.skel.bones[st.bones[k].host];
        const double dev = asset_rest_deviation_frame(h, st.bones[k].rest, st.bones[k].tail);
        max_dev = std::max(max_dev, dev);
        if (dev >= static_cast<double>(opt.rest_warn_m)) ++info.rest_warn_count;
        if (dev >= static_cast<double>(opt.rest_fail_m) && (opt.flags & MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH) == 0u) {
            err = Error();
            err.code = CODE_ASSET_REST_MISMATCH;
            err.path = "/editor/miyura_rig/bones/" + std::to_string(k);
            err.bone_name = h.name;
            err.bone_index = static_cast<int32_t>(st.bones[k].host);
            err.object_kind = OBJ_BONE;
            return false;
        }
    }

    // ---- the model the core will run, and its digests (425 names the first that differs)
    m.chain_body_first = 0;
    m.chain_ext_mask.assign(m.chain_count, 0u);
    m.x5_ref_slot.assign(m.chain_count, -1);
    if (m.has_gravity_f) {
        const double gl = std::sqrt(static_cast<double>(m.gravity_f[0]) * m.gravity_f[0] +
                                    static_cast<double>(m.gravity_f[1]) * m.gravity_f[1] +
                                    static_cast<double>(m.gravity_f[2]) * m.gravity_f[2]);
        if (gl > 0.0) m.gravity_dir = v3(m.gravity_f[0] / gl, m.gravity_f[1] / gl, m.gravity_f[2] / gl);
    }
    rebind_model(m);
    MiyuraDigestSet dg;
    if (!asset_model_digests(m, dg, err)) {
        err.path = "/model";
        return false;
    }
    const uint8_t* got[3] = {dg.topology, dg.config, dg.params};
    const char* dk[3] = {"topology", "config", "params"};
    for (int k = 0; k < 3; ++k)
        if (hex_bytes(got[k], 32) != want_digest[k]) {
            err = Error();
            err.code = CODE_ASSET_DIGEST_MISMATCH;
            err.path = std::string("/metadata/digests/") + dk[k];
            err.object_kind = OBJ_MODEL;
            return false;
        }

    // ---- commit: asset mode
    info.mode = 1u;
    info.profile_version = MIYURA_PROFILE_VERSION_3;
    info.created_abi_major = st.created_abi[0];
    info.created_abi_minor = st.created_abi[1];
    info.chain_count = m.chain_count + m.sheet_count;
    info.collision_bone_count = static_cast<uint32_t>(K);
    info.output_bone_count = static_cast<uint32_t>(m.out_rows.size());
    info.extension_count = static_cast<uint32_t>(m.ext.size());
    info.rest_max_dev_m = static_cast<float>(max_dev);
    info.flags = info_flags;
    info.reserved[0] = 3u;
    info.reserved[1] = 1u;
    info.reserved[2] = by_key;
    st.info = info;
    c.model = std::move(m);
    rebind_model(c.model);
    c.built = true;
    c.asset_mode = true;
    c.build_flags = 0u;
    c.has_chains = false;
    c.chains.clear();
    c.built_since_discovery = false;
    c.colliders.clear();
    c.has_asset = false;
    c.asset_chains.clear();
    c.asset_colliders.clear();
    c.asset = std::move(st);
    return true;
}

}  // namespace miyura_rig
