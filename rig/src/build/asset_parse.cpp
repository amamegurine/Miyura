// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <string>
#include <vector>

#include "build/build.h"
#include "topo/context.h"
#include "text/schema.h"

namespace miyura_rig {

namespace {

constexpr size_t kMaxAssetBones = 20000;

bool read_num(Schema& sc, const json::Value& v, double& out) {
    if (v.type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, &v);
    out = static_cast<double>(v.f);
    return true;
}

bool read_vec(Schema& sc, const json::Value& v, size_t n, double* out) {
    if (!sc.array(v)) return false;
    if (v.arr.size() != n) return sc.fail(CODE_OUT_OF_RANGE, &v);
    for (size_t i = 0; i < n; ++i) {
        sc.push_index(i);
        if (!read_num(sc, v.arr[i], out[i])) return false;
        sc.pop();
    }
    return true;
}

bool pick_enum(Schema& sc, const json::Value& v, std::initializer_list<const char*> names, uint32_t& out) {
    std::string s;
    if (!sc.string(v, s, 32, true)) return false;
    uint32_t i = 0;
    for (const char* n : names) {
        if (s == n) {
            out = i;
            return true;
        }
        ++i;
    }
    return sc.fail(CODE_BAD_ENUM, &v);
}

bool parse_convention(Schema& sc, const json::Value& hc, MiyuraRigHostConvention& out) {
    std::memset(&out, 0, sizeof(out));
    out.struct_size = sizeof(out);
    out.axis_map[0] = out.axis_map[4] = out.axis_map[8] = 1.0;
    out.unit_scale = 1.0;
    if (!sc.object(hc)) return false;
    if (!sc.known_fields(hc, {"matrix_order", "element_type", "quat_order", "bone_axis", "output_rotation_ref", "axis_map",
                              "unit_scale", "reference_origin", "no_orthonormalize"}))
        return false;
    const json::Value* f;
    if ((f = hc.find("matrix_order")) != nullptr) {
        sc.push("matrix_order");
        if (!pick_enum(sc, *f, {"row_major", "column_major"}, out.matrix_order)) return false;
        sc.pop();
    }
    if ((f = hc.find("element_type")) != nullptr) {
        sc.push("element_type");
        if (!pick_enum(sc, *f, {"float32", "float64"}, out.element_type)) return false;
        sc.pop();
    }
    if ((f = hc.find("quat_order")) != nullptr) {
        sc.push("quat_order");
        if (!pick_enum(sc, *f, {"wxyz", "xyzw"}, out.quat_order)) return false;
        sc.pop();
    }
    if ((f = hc.find("bone_axis")) != nullptr) {
        sc.push("bone_axis");
        if (!pick_enum(sc, *f, {"+x", "-x", "+y", "-y", "+z", "-z"}, out.bone_axis)) return false;
        sc.pop();
    }
    if ((f = hc.find("output_rotation_ref")) != nullptr) {
        sc.push("output_rotation_ref");
        if (!pick_enum(sc, *f, {"parent_pose", "own_rest"}, out.output_rotation_ref)) return false;
        sc.pop();
    }
    if ((f = hc.find("axis_map")) != nullptr) {
        sc.push("axis_map");
        if (!read_vec(sc, *f, 9, out.axis_map)) return false;
        sc.pop();
    }
    if ((f = hc.find("unit_scale")) != nullptr) {
        sc.push("unit_scale");
        if (!read_num(sc, *f, out.unit_scale)) return false;
        sc.pop();
    }
    if ((f = hc.find("reference_origin")) != nullptr) {
        sc.push("reference_origin");
        if (!read_vec(sc, *f, 3, out.reference_origin)) return false;
        sc.pop();
    }
    if ((f = hc.find("no_orthonormalize")) != nullptr) {
        sc.push("no_orthonormalize");
        if (f->type != json::Type::Bool) return sc.fail(CODE_TYPE_MISMATCH, f);
        if (f->b) out.flags |= MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE;
        sc.pop();
    }
    return true;
}

void write_matrix(const HostConvention& c, const double rest[16], double* dst) {
    // asset matrices are written row-major in the document; reorder to the host storage order
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) dst[c.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR ? 4 * r + k : 4 * k + r] = rest[4 * r + k];
}

}  // namespace

bool load_asset_document(const json::Value& doc, Context& c, Error& err) {
    Schema sc(err);
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    if (!sc.object(doc)) return false;

    // Version first: anything that is not exactly the v2 tag (v1 documents, a missing tag) is an unsupported version.
    const json::Value* tag = doc.find("schema");
    if (!tag) return sc.fail_key(CODE_UNSUPPORTED_SCHEMA_VERSION, "schema", &doc);
    sc.push("schema");
    if (tag->type != json::Type::String || tag->s != "miyura.asset/2") return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, tag);
    sc.pop();
    if (!sc.known_fields(doc, {"schema", "name", "host_convention", "world_up", "bones", "chains", "colliders"})) return false;
    if (!c.has_presets) {
        err.code = CODE_WRONG_STATE;
        return false;
    }

    const json::Value* hcv = sc.require(doc, "host_convention");
    if (!hcv) return false;
    MiyuraRigHostConvention hc;
    sc.push("host_convention");
    if (!parse_convention(sc, *hcv, hc)) return false;
    sc.pop();
    HostConvention conv;
    if (!make_host_convention(hc, conv, err)) {
        sc.push("host_convention");
        sc.fail(err.code);
        return false;
    }
    // The document's convention replaces the context's, but the host keeps feeding its own buffers: a v2 asset written by a
    // host with another buffer layout (Blender float32 / own rest vs UE float64 / parent pose) would be read wrongly. Refused.
    if (c.has_conv && (c.conv.matrix_order != conv.matrix_order || c.conv.element_type != conv.element_type ||
                       c.conv.quat_order != conv.quat_order || c.conv.output_rotation_ref != conv.output_rotation_ref)) {
        sc.push("host_convention");
        return sc.fail(CODE_BAD_HOST_CONVENTION, hcv);
    }

    // ---- bones
    const json::Value* bv = sc.require(doc, "bones");
    if (!bv) return false;
    sc.push("bones");
    if (!sc.array(*bv)) return false;
    if (bv->arr.empty()) return sc.fail(CODE_EMPTY_VALUE, bv);
    if (bv->arr.size() > kMaxAssetBones) return sc.fail(CODE_LIMIT_EXCEEDED, bv);
    const size_t nb = bv->arr.size();
    std::vector<std::string> names(nb);
    std::vector<int32_t> parent(nb, -1);
    std::vector<double> head(nb * 3), tail(nb * 3), rest(nb * 16);
    for (size_t i = 0; i < nb; ++i) {
        const json::Value& b = bv->arr[i];
        sc.push_index(i);
        if (!sc.object(b)) return false;
        if (!sc.known_fields(b, {"name", "parent", "head", "tail", "rest"})) return false;
        const json::Value* f = sc.require(b, "name");
        if (!f) return false;
        sc.push("name");
        if (!sc.string(*f, names[i], MIYURA_RIG_MAX_NAME_BYTES, true)) return false;
        sc.pop();
        for (size_t k = 0; k < i; ++k)
            if (names[k] == names[i]) return sc.fail_key(CODE_DUPLICATE_NAME, "name", f);
        if ((f = b.find("parent")) != nullptr) {
            sc.push("parent");
            if (f->type == json::Type::String) {
                int32_t pi = -1;
                for (size_t k = 0; k < nb; ++k)
                    if (bv->arr[k].find("name") && bv->arr[k].find("name")->s == f->s) pi = static_cast<int32_t>(k);
                if (pi < 0) return sc.fail(CODE_ASSET_BONE_NOT_FOUND, f);
                parent[i] = pi;
            } else if (f->type != json::Type::Null) {
                return sc.fail(CODE_TYPE_MISMATCH, f);
            }
            sc.pop();
        }
        if (!(f = sc.require(b, "head"))) return false;
        sc.push("head");
        if (!read_vec(sc, *f, 3, &head[i * 3])) return false;
        sc.pop();
        if ((f = b.find("tail")) != nullptr) {
            sc.push("tail");
            if (!read_vec(sc, *f, 3, &tail[i * 3])) return false;
            sc.pop();
        } else {
            for (int k = 0; k < 3; ++k) tail[i * 3 + static_cast<size_t>(k)] = head[i * 3 + static_cast<size_t>(k)];
        }
        double m[16] = {1, 0, 0, head[i * 3], 0, 1, 0, head[i * 3 + 1], 0, 0, 1, head[i * 3 + 2], 0, 0, 0, 1};
        if ((f = b.find("rest")) != nullptr) {
            sc.push("rest");
            if (!read_vec(sc, *f, 16, m)) return false;
            sc.pop();
        }
        write_matrix(conv, m, &rest[i * 16]);
        sc.pop();
    }
    sc.pop();

    std::vector<MiyuraRigBoneEntry> entries(nb);
    for (size_t i = 0; i < nb; ++i) {
        entries[i].name = names[i].c_str();
        entries[i].name_len = names[i].size();
        entries[i].parent = parent[i];
        entries[i].flags = 0;
    }
    MiyuraRigSkeletonDesc sd{};
    sd.struct_size = sizeof(sd);
    sd.bone_count = static_cast<uint32_t>(nb);
    sd.bones = entries.data();
    sd.rest_matrices = rest.data();
    sd.head_positions = head.data();
    sd.tail_positions = tail.data();
    HostConvention doc_conv = conv;
    doc_conv.element_type = MIYURA_RIG_ELEMENT_FLOAT64;  // the document stores binary64 values
    Skeleton skel;
    if (!build_skeleton(doc_conv, sd, skel, err)) return false;

    // ---- world up
    V3 up = v3(0.0, 1.0, 0.0);
    double up_host[3] = {0, 1, 0};
    const json::Value* uv = doc.find("world_up");
    if (uv) {
        sc.push("world_up");
        if (!read_vec(sc, *uv, 3, up_host)) return false;
        sc.pop();
    } else {
        // default: the authority up axis expressed in host axes
        up_host[0] = up_host[1] = up_host[2] = 0.0;
        up_host[conv.perm[1]] = conv.sign[1] > 0 ? 1.0 : -1.0;
    }
    {
        double a[3];
        convert_dir_d(conv, up_host, a);
        up = norm3(v3(a[0], a[1], a[2]), v3(0.0, 1.0, 0.0));
    }

    // ---- chains
    std::vector<AssetChain> chains;
    const json::Value* cv = doc.find("chains");
    if (cv) {
        sc.push("chains");
        if (!sc.array(*cv)) return false;
        for (size_t i = 0; i < cv->arr.size(); ++i) {
            const json::Value& ch = cv->arr[i];
            sc.push_index(i);
            if (!sc.object(ch)) return false;
            if (!sc.known_fields(ch, {"root_bone", "preset", "collision"})) return false;
            AssetChain a;
            const json::Value* f = sc.require(ch, "root_bone");
            if (!f) return false;
            sc.push("root_bone");
            if (!sc.string(*f, a.root_name, MIYURA_RIG_MAX_NAME_BYTES, true)) return false;
            bool found = false;
            for (const std::string& n : names)
                if (n == a.root_name) found = true;
            if (!found) return sc.fail(CODE_ASSET_BONE_NOT_FOUND, f);
            sc.pop();
            if ((f = ch.find("preset")) != nullptr) {
                sc.push("preset");
                if (!sc.string(*f, a.preset, MIYURA_RIG_MAX_NAME_BYTES, true)) return false;
                if (c.presets.find(a.preset) < 0) return sc.fail(CODE_NOT_FOUND, f);
                sc.pop();
            }
            if ((f = ch.find("collision")) != nullptr) {
                sc.push("collision");
                if (f->type != json::Type::Bool) return sc.fail(CODE_TYPE_MISMATCH, f);
                a.collision = f->b;
                sc.pop();
            }
            chains.push_back(std::move(a));
            sc.pop();
        }
        sc.pop();
    }

    // ---- colliders
    std::vector<AssetCollider> cols;
    const json::Value* kv = doc.find("colliders");
    if (kv) {
        sc.push("colliders");
        if (!sc.array(*kv)) return false;
        if (kv->arr.size() > MIYURA_MAX_COLLIDERS) return sc.fail(CODE_LIMIT_EXCEEDED, kv);
        for (size_t i = 0; i < kv->arr.size(); ++i) {
            const json::Value& k = kv->arr[i];
            sc.push_index(i);
            if (!sc.object(k)) return false;
            if (!sc.known_fields(k, {"bone", "a", "b", "radius", "zone"})) return false;
            AssetCollider a;
            const json::Value* f = sc.require(k, "bone");
            if (!f) return false;
            sc.push("bone");
            if (!sc.string(*f, a.bone, MIYURA_RIG_MAX_NAME_BYTES, true)) return false;
            bool found = false;
            for (const std::string& n : names)
                if (n == a.bone) found = true;
            if (!found) return sc.fail(CODE_ASSET_BONE_NOT_FOUND, f);
            sc.pop();
            double pa[3], pb[3];
            if (!(f = sc.require(k, "a"))) return false;
            sc.push("a");
            if (!read_vec(sc, *f, 3, pa)) return false;
            sc.pop();
            if ((f = k.find("b")) != nullptr) {
                sc.push("b");
                if (!read_vec(sc, *f, 3, pb)) return false;
                sc.pop();
            } else {
                std::memcpy(pb, pa, sizeof(pb));
            }
            double ra[3], rb[3];
            convert_point_d(conv, pa, ra);
            convert_point_d(conv, pb, rb);
            a.a = v3(ra[0], ra[1], ra[2]);
            a.b = v3(rb[0], rb[1], rb[2]);
            if (!(f = sc.require(k, "radius"))) return false;
            sc.push("radius");
            double r = 0.0;
            if (!read_num(sc, *f, r)) return false;
            if (!(r >= 0.0)) return sc.fail(CODE_OUT_OF_RANGE, f);
            a.radius = r * conv.unit_scale;
            sc.pop();
            if ((f = k.find("zone")) != nullptr) {
                sc.push("zone");
                uint32_t z = 0;
                if (!pick_enum(sc, *f, {"head", "torso_leg", "upper_arm", "forearm_hand"}, z)) return false;
                a.zone = 1u << z;
                sc.pop();
            }
            cols.push_back(std::move(a));
            sc.pop();
        }
        sc.pop();
    }

    // ---- commit: everything after the host convention is rebuilt from the asset
    c.has_conv = true;
    c.conv = conv;
    c.has_skel = true;
    c.skel = std::move(skel);
    c.has_up = true;
    c.up = up;
    c.skin = SkinData();
    c.classified = false;
    c.has_chains = false;
    c.built = false;
    c.ov = Overrides();
    c.asset_chains = std::move(chains);
    c.asset_colliders = std::move(cols);
    c.has_asset = true;
    return true;
}

}  // namespace miyura_rig
