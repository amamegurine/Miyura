// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "core/myr_state_io.h"

#include <cstring>

#include "core/myr_sha256.h"

namespace miyura {

namespace {

constexpr uint32_t kHeaderSize = 128;
constexpr uint32_t kMetaSize = 112;
constexpr uint32_t kSchemaVersion = 1;
constexpr uint32_t kFlagExtRegion = 1u;
constexpr uint32_t kFlagMetaRegion = 2u;
const uint8_t kMagic[8] = {'S', 'O', 'Y', 'O', 'G', 'I', 'S', 'T'};
const uint8_t kSgex[4] = {'S', 'G', 'E', 'X'};
const uint8_t kSgtp[4] = {'S', 'G', 'T', 'P'};

enum : uint32_t {
    O_MAGIC = 0x00,
    O_HEADER_SIZE = 0x08,
    O_TOTAL = 0x0C,
    O_ABI_MAJOR = 0x10,
    O_ABI_MINOR = 0x12,
    O_SCHEMA = 0x14,
    O_PROFILE = 0x18,
    O_RUN_MODE = 0x1C,
    O_FLAGS = 0x20,
    O_RESERVED0 = 0x24,
    O_STEPS = 0x28,
    O_MODEL_DIGEST = 0x30,
    O_CONFIG_DIGEST = 0x50,
    O_CHECKSUM = 0x70,
};
enum : uint32_t {
    M_MAGIC = 0,
    M_VERSION = 4,
    M_EXT_BYTES = 8,
    M_RESERVED0 = 12,
    M_TOPOLOGY = 16,
    M_CONFIG_TOPOLOGY = 48,
    M_PARAMS = 80,
};

void put16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}
void put32(uint8_t* p, uint32_t v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i));
}
void put64(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i));
}
uint16_t get16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t get32(const uint8_t* p) {
    uint32_t v = 0;
    for (int i = 3; i >= 0; --i) v = (v << 8) | p[i];
    return v;
}
uint64_t get64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | p[i];
    return v;
}

uint64_t payload_u64(const uint8_t* payload, uint32_t off) {
    uint64_t v;
    std::memcpy(&v, payload + off, 8);
    return v;
}
uint32_t payload_u32(const uint8_t* payload, uint32_t off) {
    uint32_t v;
    std::memcpy(&v, payload + off, 4);
    return v;
}

bool payload_invariants_ok(const MiyuraInstance* inst, const uint8_t* payload, const uint8_t* header, bool legacy) {
    const StateLayout& L = inst->layout;
    const Model& m = inst->model;
    if (payload_u64(payload, L.completed_steps) != get64(header + O_STEPS)) return false;
    if (legacy) {
        if (std::memcmp(payload + L.model_digest, header + O_MODEL_DIGEST, 32) != 0) return false;
        if (std::memcmp(payload + L.config_digest, header + O_CONFIG_DIGEST, 32) != 0) return false;
    }
    if (payload[L.has_interp] > 1 || payload[L.has_prev_ext] > 1) return false;
    for (uint32_t c = 0; c < m.M; ++c) {
        const uint8_t* f = payload + L.chain_flags + c * CF_COUNT;
        if (f[CF_PENDING_ADVANCE] > 1 || f[CF_DONE] > 1 || f[CF_RESET_REQ] > 2 || f[CF_RESET_DONE] > 1 ||
            f[CF_MOVE_CANCEL_DONE] > 1)
            return false;
        const uint32_t vp = payload_u32(payload, L.cache_valid + (c * 2 + 0) * 4);
        const uint32_t vs = payload_u32(payload, L.cache_valid + (c * 2 + 1) * 4);
        const ChainParam& ch = m.chains[c];
        if (vp > ch.prim_count || vs > ch.sec_count) return false;
        for (uint32_t i = 0; i < vp; ++i) {
            const uint32_t t = payload_u32(payload, L.cache_type + (ch.prim_first + i) * 4);
            if (t < 1 || t > 5) return false;
        }
        for (uint32_t i = 0; i < vs; ++i) {
            const uint32_t t = payload_u32(payload, L.cache_type + (ch.sec_first + i) * 4);
            if (t < 1 || t > 5) return false;
        }
    }
    for (uint32_t j = 0; j < m.total_colliders; ++j)
        if (payload_u32(payload, L.cache_type + j * 4) > 5) return false;
    return true;
}

bool ext_region_ok(const MiyuraInstance* inst, const uint8_t* region, uint32_t region_bytes) {
    const ext::ExtTable& t = inst->ext;
    if (region_bytes != ext::sgex_region_bytes(t)) return false;
    if (std::memcmp(region, kSgex, 4) != 0) return false;
    if (get32(region + 4) != t.count) return false;
    uint32_t pos = 8;
    for (uint32_t i = 0; i < t.count; ++i) {
        const ext::ExtSlot& s = t.slots[i];
        if (pos + 12u + s.state_bytes > region_bytes) return false;
        if (get32(region + pos) != s.d->id || get32(region + pos + 4) != s.d->version ||
            get32(region + pos + 8) != s.state_bytes)
            return false;
        pos += 12;
        if (s.d->check_loaded_state &&
            !s.d->check_loaded_state(inst, s.params, s.params_bytes, region + pos, s.state_bytes))
            return false;
        pos += s.state_bytes;
    }
    return pos == region_bytes;
}

}

uint32_t snapshot_size(const MiyuraInstance* inst) {
    return kHeaderSize + inst->layout.float_end + ext::sgex_region_bytes(inst->ext) + kMetaSize;
}

void snapshot_write(const MiyuraInstance* inst, uint8_t* buf) {
    const StateLayout& L = inst->layout;
    const ext::ExtTable& t = inst->ext;
    const uint32_t base = L.float_end;
    const uint32_t sgex = ext::sgex_region_bytes(t);
    const uint32_t total = kHeaderSize + base + sgex + kMetaSize;
    uint8_t* payload = buf + kHeaderSize;

    std::memcpy(payload, inst->state, base);
    if (t.count != 0) {
        uint8_t* p = payload + base;
        std::memcpy(p, kSgex, 4);
        put32(p + 4, t.count);
        uint32_t pos = 8;
        for (uint32_t i = 0; i < t.count; ++i) {
            const ext::ExtSlot& s = t.slots[i];
            put32(p + pos, s.d->id);
            put32(p + pos + 4, s.d->version);
            put32(p + pos + 8, s.state_bytes);
            pos += 12;
            if (s.state_bytes) std::memcpy(p + pos, inst->state + s.state_offset, s.state_bytes);
            pos += s.state_bytes;
        }
    }
    uint8_t* meta = payload + base + sgex;
    std::memset(meta, 0, kMetaSize);
    std::memcpy(meta + M_MAGIC, kSgtp, 4);
    put32(meta + M_VERSION, 1);
    put32(meta + M_EXT_BYTES, sgex);
    put32(meta + M_RESERVED0, 0);
    std::memcpy(meta + M_TOPOLOGY, inst->digests.topology_digest, 32);
    std::memcpy(meta + M_CONFIG_TOPOLOGY, inst->digests.config_topology_digest, 32);
    std::memcpy(meta + M_PARAMS, inst->digests.params_digest, 32);

    std::memset(buf, 0, kHeaderSize);
    std::memcpy(buf + O_MAGIC, kMagic, 8);
    put32(buf + O_HEADER_SIZE, kHeaderSize);
    put32(buf + O_TOTAL, total);
    put16(buf + O_ABI_MAJOR, static_cast<uint16_t>(MIYURA_ABI_MAJOR));
    put16(buf + O_ABI_MINOR, static_cast<uint16_t>(t.abi_minor));
    put32(buf + O_SCHEMA, kSchemaVersion);
    put32(buf + O_PROFILE, inst->profile_version);
    put32(buf + O_RUN_MODE, inst->run_mode);
    put32(buf + O_FLAGS, kFlagMetaRegion | (t.count != 0 ? kFlagExtRegion : 0u));
    put32(buf + O_RESERVED0, 0);
    put64(buf + O_STEPS, payload_u64(inst->state, L.completed_steps));
    std::memcpy(buf + O_MODEL_DIGEST, inst->digests.model_digest, 32);
    std::memcpy(buf + O_CONFIG_DIGEST, inst->digests.config_ext_digest, 32);
    uint8_t h[32];
    sha256(payload, total - kHeaderSize, h);
    std::memcpy(buf + O_CHECKSUM, h, 16);
}

MiyuraStatus snapshot_load(MiyuraInstance* inst, const uint8_t* buf, uint32_t bytes) {
    const MiyuraStatus bad = MIYURA_ERR_INVALID_STATE_BLOB;
    const StateLayout& L = inst->layout;
    if (bytes < kHeaderSize) return bad;
    if (std::memcmp(buf + O_MAGIC, kMagic, 8) != 0) return bad;
    if (get32(buf + O_HEADER_SIZE) != kHeaderSize) return bad;
    if (get32(buf + O_TOTAL) != bytes) return bad;
    const uint32_t abi_minor = get16(buf + O_ABI_MINOR);
    if (get16(buf + O_ABI_MAJOR) != MIYURA_ABI_MAJOR || get32(buf + O_SCHEMA) != kSchemaVersion ||
        abi_minor > MIYURA_ABI_MINOR)
        return bad;
    const uint32_t flags = get32(buf + O_FLAGS);
    if ((flags & ~(kFlagExtRegion | kFlagMetaRegion)) != 0) return bad;
    if (((flags & kFlagExtRegion) != 0) != (inst->ext.count != 0)) return bad;
    const bool has_meta = (flags & kFlagMetaRegion) != 0;
    if (abi_minor >= 1 && !has_meta) return bad;
    if (abi_minor == 0 && has_meta) return bad;
    if (get32(buf + O_RESERVED0) != 0) return bad;
    if (get32(buf + O_PROFILE) != inst->profile_version || get32(buf + O_RUN_MODE) != inst->run_mode) return bad;
    const uint32_t payload_bytes = bytes - kHeaderSize;
    const uint8_t* payload = buf + kHeaderSize;
    {
        uint8_t h[32];
        sha256(payload, payload_bytes, h);
        if (std::memcmp(h, buf + O_CHECKSUM, 16) != 0) return bad;
    }
    uint32_t ext_region = 0;
    if (has_meta) {
        if (payload_bytes < kMetaSize) return bad;
        const uint8_t* meta = payload + payload_bytes - kMetaSize;
        if (std::memcmp(meta + M_MAGIC, kSgtp, 4) != 0) return bad;
        if (get32(meta + M_VERSION) != 1 || get32(meta + M_RESERVED0) != 0) return bad;
        ext_region = get32(meta + M_EXT_BYTES);
        if (ext_region > payload_bytes - kMetaSize) return bad;
        if ((flags & kFlagExtRegion) == 0) {
            if (ext_region != 0) return bad;
        } else if (ext_region < 8) {
            return bad;
        }
        if (std::memcmp(meta + M_TOPOLOGY, inst->digests.topology_digest, 32) != 0) return bad;
        if (std::memcmp(meta + M_CONFIG_TOPOLOGY, inst->digests.config_topology_digest, 32) != 0) return bad;
    } else {
        if (std::memcmp(buf + O_MODEL_DIGEST, inst->digests.model_digest, 32) != 0) return bad;
        if (std::memcmp(buf + O_CONFIG_DIGEST, inst->digests.config_ext_digest, 32) != 0) return bad;
    }
    const uint32_t base_len = payload_bytes - ext_region - (has_meta ? kMetaSize : 0u);
    if (base_len != L.float_end) return bad;
    if (inst->ext.count != 0 && !ext_region_ok(inst, payload + base_len, ext_region)) return bad;
    if (!payload_invariants_ok(inst, payload, buf, !has_meta)) return bad;

    std::memcpy(inst->state, payload, base_len);
    if (inst->ext.count != 0) {
        const uint8_t* p = payload + base_len + 8;
        for (uint32_t i = 0; i < inst->ext.count; ++i) {
            const ext::ExtSlot& s = inst->ext.slots[i];
            p += 12;
            if (s.state_bytes) std::memcpy(inst->state + s.state_offset, p, s.state_bytes);
            p += s.state_bytes;
        }
    }
    return MIYURA_OK;
}

}
