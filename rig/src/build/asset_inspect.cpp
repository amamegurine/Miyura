// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <string>
#include <vector>

#include "build/asset_v3.h"
#include "build/migrate.h"
#include "schema/ext_registry.h"

namespace miyura_rig {

namespace {

const json::Value* obj_field(const json::Value* o, const char* k) {
    return (o && o->type == json::Type::Object) ? o->find(k) : nullptr;
}
bool uint_of(const json::Value* v, uint64_t& out) { return v && v->type == json::Type::Number && v->as_uint64(out); }
size_t arr_size(const json::Value* v) { return (v && v->type == json::Type::Array) ? v->arr.size() : 0u; }

void put_abi(std::string& o, const char* key, const json::Value* v, bool patch) {
    o += ",\"";
    o += key;
    o += "\":";
    uint64_t a = 0, b = 0, c = 0;
    if (!uint_of(obj_field(v, "major"), a) || !uint_of(obj_field(v, "minor"), b) ||
        (patch && !uint_of(obj_field(v, "patch"), c))) {
        o += "null";
        return;
    }
    o += "{\"major\":" + std::to_string(a) + ",\"minor\":" + std::to_string(b);
    if (patch) o += ",\"patch\":" + std::to_string(c);
    o += '}';
}

}  // namespace

void asset_inspect(const char* data, size_t len, std::string& o) {
    std::vector<std::string> why;
    json::Value doc;
    Error e;
    const bool parsed = data && json::parse(data, len, doc, e) && doc.type == json::Type::Object;
    std::string schema;
    if (parsed) {
        const json::Value* s = doc.find("schema");
        if (s && s->type == json::Type::String) schema = s->s;
    }
    uint32_t ver = 0;
    if (schema == "miyura.asset/1") ver = 1;
    else if (schema == MIYURA_RIG_SCHEMA_ASSET_V2) ver = 2;
    else if (schema == MIYURA_RIG_SCHEMA_ASSET_V3) ver = 3;
    const json::Value* md = parsed ? doc.find("metadata") : nullptr;
    const json::Value* ed = parsed ? doc.find("editor") : nullptr;
    const bool binding = obj_field(ed, "miyura_rig") != nullptr;
    const bool has_model = parsed && doc.find("model") != nullptr;

    o = "{\"format\":\"miyura.inspect/1\",\"schema\":";
    if (schema.empty()) o += "null";
    else put_json_string(o, schema);
    o += ",\"schema_version\":" + std::to_string(ver);
    o += ",\"form\":";
    if (ver == 3) o += has_model ? "\"full\"" : "\"compact\"";
    else o += "null";
    uint64_t prof = 0;
    o += ",\"profile_version\":";
    o += uint_of(obj_field(md, "profile_version"), prof) ? std::to_string(prof) : (ver == 2 ? "3" : "null");
    put_abi(o, "created_abi", obj_field(md, "created_abi"), false);
    put_abi(o, "rig_abi", obj_field(md, "rig_abi"), true);
    o += ",\"binding\":";
    o += binding ? "true" : "false";

    // extensions the document selects, and whether this library configures them at that version
    bool ext_ok = true;
    o += ",\"extensions\":[";
    const json::Value* ex = obj_field(md, "extensions");
    for (size_t i = 0; i < arr_size(ex); ++i) {
        uint64_t id = 0, v = 0;
        const bool ok_id = uint_of(obj_field(&ex->arr[i], "extension_id"), id);
        uint_of(obj_field(&ex->arr[i], "version"), v);
        const int32_t reg = ok_id && id <= 0xFFFFFFFFull ? ext_index_of_id(static_cast<uint32_t>(id)) : -1;
        const bool sup = reg >= 0 && ext_def(static_cast<uint32_t>(reg)).version == v;
        ext_ok = ext_ok && sup;
        if (i) o += ',';
        o += "{\"extension_id\":" + std::to_string(id) + ",\"version\":" + std::to_string(v) +
             ",\"supported\":" + (sup ? "true" : "false") + '}';
    }
    o += ']';

    // counts
    const json::Value* model = parsed ? doc.find("model") : nullptr;
    o += ",\"counts\":{";
    if (ver == 2) {
        o += "\"bones\":" + std::to_string(arr_size(parsed ? doc.find("bones") : nullptr)) +
             ",\"chains\":" + std::to_string(arr_size(parsed ? doc.find("chains") : nullptr)) +
             ",\"colliders\":" + std::to_string(arr_size(parsed ? doc.find("colliders") : nullptr));
    } else {
        o += "\"bones\":" + std::to_string(arr_size(parsed ? doc.find("bone_table") : nullptr)) +
             ",\"chains\":" + std::to_string(arr_size(obj_field(model, "chains"))) +
             ",\"sheets\":" + std::to_string(arr_size(obj_field(model, "sheets"))) +
             ",\"colliders\":" + std::to_string(arr_size(obj_field(model, "colliders"))) +
             ",\"outputs\":" + std::to_string(arr_size(obj_field(obj_field(ed, "miyura_rig"), "outputs")));
    }
    o += '}';

    // loadable by load_asset_ex, and why not
    if (!parsed) why.push_back(data ? "not a JSON object" : "no data");
    else if (ver == 0) why.push_back("unknown schema");
    else if (ver == 1) why.push_back("v1 asset: open it with the archived 0.1.1 plug-in / DLL to reproduce it, or migrate it (migrate_asset)");
    else if (ver == 3) {
        if (!binding) why.push_back("no editor.miyura_rig binding");
        if (prof != MIYURA_PROFILE_VERSION_3) why.push_back("profile not supported");
        if (!ext_ok) why.push_back("extension not supported");
    }
    o += ",\"needs\":";
    o += ver == 2   ? "\"host convention and presets\""
         : ver == 3 ? (has_model ? "\"host convention and host skeleton\"" : "\"host convention\"")
                    : "null";
    o += ",\"loadable\":";
    o += why.empty() ? "true" : "false";
    o += ",\"reasons\":[";
    for (size_t i = 0; i < why.size(); ++i) {
        if (i) o += ',';
        put_json_string(o, why[i]);
    }
    o += ']';
    // v1: what a migration to profile 3 would convert, approximate or drop
    if (ver == 1) {
        MigrationReport rep;
        inspect_v1_items(doc, rep);
        o += ",\"migration\":";
        o += rep.text();
    }
    o += '}';
}

}  // namespace miyura_rig
