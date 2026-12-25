// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "state/myr_state_io.h"

#include <cstdint>
#include <cstring>

#include "common/myr_error.h"
#include "common/myr_sha256.h"
#include "state/myr_base_state.h"

namespace miyura {

namespace {

constexpr size_t kHeaderBytes = 64u;
constexpr size_t kTrailerBytes = 32u;
// Legacy v1 8-byte snapshot magic (numeric constant only, used strictly for v1 rejection).
constexpr uint64_t kLegacyV1SnapshotMagic = 0x545349474F594F53ULL;

inline void write_u32_le(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xffu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

inline void write_u64_le(uint8_t* dst, uint64_t v) {
    write_u32_le(dst, static_cast<uint32_t>(v & 0xffffffffULL));
    write_u32_le(dst + 4, static_cast<uint32_t>(v >> 32));
}

inline uint32_t read_u32_le(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

inline uint64_t read_u64_le(const uint8_t* src) {
    return static_cast<uint64_t>(read_u32_le(src)) |
           (static_cast<uint64_t>(read_u32_le(src + 4)) << 32);
}

bool check_f32_array_finite(const uint8_t* base, size_t off, size_t count) {
    const uint8_t* p = base + off;
    for (size_t i = 0; i < count; ++i) {
        float v = 0.0f;
        std::memcpy(&v, p + i * 4u, 4u);
        if (!is_finite_f32(v)) return false;
    }
    return true;
}

bool validate_persistent_payload(const Model& m, const StateLayout& ly, const uint8_t* payload) {
    PersistentHeader hdr{};
    std::memcpy(&hdr, payload + ly.off_hdr, sizeof hdr);
    if (!is_finite_f32(hdr.accumulator_sec) || hdr.accumulator_sec < 0.0f) return false;
    if (!is_finite_f32(hdr.dt_dropped_total_sec) || hdr.dt_dropped_total_sec < 0.0f) return false;
    if (hdr.initialized > 1u || hdr.reserved0 != 0u) return false;

    const size_t N = m.total_chain_nodes;
    const size_t R = m.root_slot_count;
    const size_t C = m.collider_count;
    if (!check_f32_array_finite(payload, ly.off_p, N * 3u)) return false;
    if (!check_f32_array_finite(payload, ly.off_p_prev, N * 3u)) return false;
    if (!check_f32_array_finite(payload, ly.off_v, N * 3u)) return false;
    if (!check_f32_array_finite(payload, ly.off_prev_seg_dir, N * 3u)) return false;
    if (!check_f32_array_finite(payload, ly.off_mat_out, N * 16u)) return false;
    if (!check_f32_array_finite(payload, ly.off_prev_root, R * 16u)) return false;
    if (!check_f32_array_finite(payload, ly.off_coll_prev_a, C * 3u)) return false;
    if (!check_f32_array_finite(payload, ly.off_coll_prev_b, C * 3u)) return false;
    if (!check_f32_array_finite(payload, ly.off_coll_prev_m, C * 16u)) return false;
    if (m.sheet_count > 0u) {
        const size_t SP = m.total_sheet_particles;
        const size_t SB = m.total_sheet_bones;
        if (!check_f32_array_finite(payload, ly.off_sheet_p, SP * 3u)) return false;
        if (!check_f32_array_finite(payload, ly.off_sheet_p_prev, SP * 3u)) return false;
        if (!check_f32_array_finite(payload, ly.off_sheet_bone_mat_out, SB * 16u)) return false;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// v2: the 2.0 format and its frozen load order, written and read only by v2-compatible instances.

size_t v2_size(const MiyuraInstance* inst) { return kHeaderBytes + inst->layout.persistent_bytes + kTrailerBytes; }

MiyuraStatus save_v2(const MiyuraInstance* inst, void* buf, size_t cap, size_t* out_written) {
    const size_t need = v2_size(inst);
    if (cap < need) return MIYURA_ERR_BUFFER_TOO_SMALL;

    uint8_t* dst = static_cast<uint8_t*>(buf);
    std::memset(dst, 0, kHeaderBytes);
    write_u64_le(dst + 0u, MIYURA_SNAPSHOT_MAGIC_U64);
    write_u32_le(dst + 8u, MIYURA_SNAPSHOT_VERSION);
    write_u32_le(dst + 12u, MIYURA_ABI_MAJOR);
    write_u32_le(dst + 16u, 0u);  // v2 header minor is always 0
    write_u32_le(dst + 20u, static_cast<uint32_t>(inst->layout.persistent_bytes));
    std::memcpy(dst + 24u, inst->model.digest, 32u);
    write_u32_le(dst + 56u, 0u);
    write_u32_le(dst + 60u, 0u);

    std::memcpy(dst + kHeaderBytes, inst->block, inst->layout.persistent_bytes);

    uint8_t digest[32];
    sha256(dst, kHeaderBytes + inst->layout.persistent_bytes, digest);
    std::memcpy(dst + kHeaderBytes + inst->layout.persistent_bytes, digest, kTrailerBytes);

    if (out_written) *out_written = need;
    return MIYURA_OK;
}

// failure location: the field that failed, as its start offset in the base state.
uint32_t first_bad_field(const Model& m, const StateLayout& ly, const uint8_t* payload);

// Steps 2..12 of (step 1, the NULL check, is done by the caller). e gets the snapshot offset of the field that
// failed.
MiyuraStatus load_v2(MiyuraInstance* inst, const uint8_t* src, size_t size, ErrDetail* e) {
    auto bad = [e](MiyuraStatus st, uint32_t off) { return efail(e, st, MIYURA_STAGE_SNAPSHOT, off); };
    if (size < 16u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, MIYURA_ERROR_NO_FIELD);

    const uint64_t magic = read_u64_le(src + 0u);
    if (magic == kLegacyV1SnapshotMagic) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 0u);
    if (magic != MIYURA_SNAPSHOT_MAGIC_U64) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 0u);

    const uint32_t version = read_u32_le(src + 8u);
    const uint32_t abi_major = read_u32_le(src + 12u);
    if (version != MIYURA_SNAPSHOT_VERSION) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 8u);
    if (abi_major != MIYURA_ABI_MAJOR) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 12u);
    if (size != v2_size(inst)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, MIYURA_ERROR_NO_FIELD);

    const uint32_t abi_minor = read_u32_le(src + 16u);
    if (abi_minor != 0u) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 16u);  // step 6: only minor 0

    const uint32_t payload_bytes = read_u32_le(src + 20u);
    if (payload_bytes != inst->layout.persistent_bytes) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 20u);
    if (read_u32_le(src + 56u) != 0u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 56u);
    if (read_u32_le(src + 60u) != 0u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 60u);
    if (std::memcmp(src + 24u, inst->model.digest, 32u) != 0) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 24u);

    uint8_t expected_hash[32];
    sha256(src, kHeaderBytes + inst->layout.persistent_bytes, expected_hash);
    if (std::memcmp(src + kHeaderBytes + inst->layout.persistent_bytes, expected_hash, kTrailerBytes) != 0) {
        return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(kHeaderBytes + inst->layout.persistent_bytes));
    }

    const uint8_t* payload = src + kHeaderBytes;
    if (!validate_persistent_payload(inst->model, inst->layout, payload)) {
        return bad(MIYURA_ERR_CORRUPT_SNAPSHOT,
                   static_cast<uint32_t>(kHeaderBytes) + first_bad_field(inst->model, inst->layout, payload));
    }

    // Atomic commit after full verification
    std::memcpy(inst->block, payload, inst->layout.persistent_bytes);
    return MIYURA_OK;
}

// ---------------------------------------------------------------------------------------------------------------
// v3: every other profile-3 instance.

constexpr size_t kV3Header = 192u;
constexpr size_t kV3Min = kV3Header + kTrailerBytes;  // 224
constexpr size_t kV2Min = kHeaderBytes + kTrailerBytes;  // 96
constexpr size_t kEntryHead = 24u;  // id, version, class, flags, u64 state bytes

// one entry per selected extension, its H-class state (S and N carry none) padded to 8 bytes.
uint64_t entry_state_bytes(const ExtSlot& s) {
    return s.d->state_class == MIYURA_EXT_STATE_HISTORY ? s.state_bytes : 0u;
}
size_t pad8(uint64_t n) { return static_cast<size_t>((8u - (n & 7u)) & 7u); }
size_t ext_area_bytes(const MiyuraInstance* inst) {
    size_t n = 0u;
    for (const ExtSlot& s : inst->ext.slots) n += kEntryHead + entry_state_bytes(s) + pad8(entry_state_bytes(s));
    return n;
}
const uint8_t* hist_ptr(const MiyuraInstance* inst, const ExtSlot& s) {
    return reinterpret_cast<const uint8_t*>(inst->ext.hist.data()) + s.state_off;
}

// The sheet contacts of the last substep (normals, then hit bytes, zero padding to 8): the rest-shape term of the next
// substep reads them before it clears them (not with MIYURA_SHEET_FLAG_MOVING_BODY), so a run cannot resume bit-exactly
// without them. The base state is frozen with profile 3, so a v3 snapshot carries them in an area of its own
// between the extension area and the trailer, marked by header flag bit 0. A model without sheets has no such area and
// flags 0.
// TODO: v2 is frozen byte for byte and cannot carry them: a v2-compatible instance (REFERENCE, no extensions)
// saved while a moving sheet touches a collider resumes close to, but not bit-exactly, the saving run. rollback_save
// leaves them out as well, so a step that failed on a non-finite value does not restore them.
constexpr uint32_t kV3FlagSheetContacts = 1u;
size_t contact_area_bytes(const MiyuraInstance* inst) {
    if (inst->model.sheet_count == 0u) return 0u;
    const size_t n = static_cast<size_t>(inst->model.total_sheet_particles) * (sizeof(V3) + 1u);
    return n + pad8(n);
}

size_t v3_size(const MiyuraInstance* inst) {
    return kV3Header + inst->layout.persistent_bytes + ext_area_bytes(inst) + contact_area_bytes(inst) + kTrailerBytes;
}

MiyuraStatus save_v3(const MiyuraInstance* inst, void* buf, size_t cap, size_t* out_written) {
    const size_t need = v3_size(inst);
    if (cap < need) return MIYURA_ERR_BUFFER_TOO_SMALL;
    const size_t base = inst->layout.persistent_bytes;
    const size_t ext = ext_area_bytes(inst);
    const size_t contacts = contact_area_bytes(inst);

    uint8_t* dst = static_cast<uint8_t*>(buf);
    std::memset(dst, 0, kV3Header);
    write_u64_le(dst + 0u, MIYURA_SNAPSHOT_MAGIC_U64);
    write_u32_le(dst + 8u, MIYURA_SNAPSHOT_VERSION_V3);
    write_u32_le(dst + 12u, static_cast<uint32_t>(kV3Header));
    write_u32_le(dst + 16u, MIYURA_ABI_MAJOR);
    write_u32_le(dst + 20u, MIYURA_ABI_MINOR);
    write_u32_le(dst + 24u, inst->profile_version);
    write_u32_le(dst + 28u, inst->run_mode);
    write_u32_le(dst + 32u, kBaseLayoutVersion);
    write_u32_le(dst + 36u, contacts ? kV3FlagSheetContacts : 0u);
    write_u64_le(dst + 40u, static_cast<uint64_t>(need));
    write_u64_le(dst + 48u, static_cast<uint64_t>(base));
    write_u32_le(dst + 56u, static_cast<uint32_t>(inst->extensions.size()));
    write_u32_le(dst + 60u, static_cast<uint32_t>(ext));
    std::memcpy(dst + 64u, inst->digests.topology, 32u);
    std::memcpy(dst + 96u, inst->digests.config, 32u);
    std::memcpy(dst + 128u, inst->digests.params, 32u);
    std::memcpy(dst + 160u, inst->digests.model_v2, 32u);
    std::memcpy(dst + kV3Header, inst->block, base);  // padding inside the block is always zero
    uint8_t* x = dst + kV3Header + base;
    for (const ExtSlot& s : inst->ext.slots) {
        const uint64_t sb = entry_state_bytes(s);
        write_u32_le(x + 0u, s.d->id);
        write_u32_le(x + 4u, s.d->version);
        write_u32_le(x + 8u, s.d->state_class);
        write_u32_le(x + 12u, 0u);
        write_u64_le(x + 16u, sb);
        if (sb) std::memcpy(x + kEntryHead, hist_ptr(inst, s), static_cast<size_t>(sb));
        std::memset(x + kEntryHead + sb, 0, pad8(sb));
        x += kEntryHead + static_cast<size_t>(sb) + pad8(sb);
    }
    if (contacts) {
        const size_t SP = inst->model.total_sheet_particles;
        std::memset(x, 0, contacts);
        std::memcpy(x, inst->block + inst->layout.off_sheet_coll_norm, SP * sizeof(V3));
        std::memcpy(x + SP * sizeof(V3), inst->block + inst->layout.off_sheet_coll_hit, SP);
    }
    sha256(dst, need - kTrailerBytes, dst + need - kTrailerBytes);
    if (out_written) *out_written = need;
    return MIYURA_OK;
}

// (v3 only): side signs in {-1, 0, 1}, validity flags in {0, 1}, contact flags only bits 2 and 3, and
// every padding byte zero. Returns the base-state offset of the first failing field, or SIZE_MAX when all pass.
size_t v3_extra_check(const Model& m, const StateLayout& ly, const uint8_t* payload) {
    BaseField f[kBaseFieldMax];
    const uint32_t nf = base_state_fields(m, ly, f);
    size_t cur = 0u;
    for (uint32_t i = 0; i < nf; ++i) {
        for (size_t b = cur; b < f[i].offset; ++b)
            if (payload[b] != 0u) return cur;  // padding before this field
        const uint8_t* p = payload + f[i].offset;
        for (size_t k = 0; k < f[i].count; ++k) {
            const uint8_t v = p[k];
            bool ok = true;
            if (f[i].region == 7u) ok = v == 0x00u || v == 0x01u || v == 0xFFu;  // i8 -1 / 0 / 1
            else if (f[i].region == 9u || f[i].region == 13u) ok = v <= 1u;
            else if (f[i].region == 17u) ok = (v & ~0x0Cu) == 0u;
            if (!ok) return f[i].offset;
            if (f[i].elem_bytes != 1u) break;  // only the byte fields carry value-range rules
        }
        cur = f[i].offset + f[i].elem_bytes * f[i].count;
    }
    for (size_t b = cur; b < ly.persistent_bytes; ++b)
        if (payload[b] != 0u) return cur;  // tail padding to 64
    return SIZE_MAX;
}

// steps 2..13 for a non-v2-compatible profile-3 instance.
MiyuraStatus load_v3(MiyuraInstance* inst, const uint8_t* src, size_t size, ErrDetail* e, uint32_t* out_format,
                     bool* out_params_differ) {
    auto bad = [e](MiyuraStatus st, size_t off, int32_t obj = -1) {
        return efail(e, st, MIYURA_STAGE_SNAPSHOT, static_cast<uint32_t>(off), obj);
    };
    const size_t NOF = MIYURA_ERROR_NO_FIELD;
    if (size < 16u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);                                   // 2
    const uint64_t magic = read_u64_le(src);                                                        // 3
    if (magic == kLegacyV1SnapshotMagic) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 0u);
    if (magic != MIYURA_SNAPSHOT_MAGIC_U64) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 0u);
    const uint32_t version = read_u32_le(src + 8u);
    if (version == MIYURA_SNAPSHOT_VERSION) {                                                       // 4
        if (read_u32_le(src + 12u) != MIYURA_ABI_MAJOR) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 12u);
        if (size < kV2Min) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);
        uint8_t h[32];
        sha256(src, size - kTrailerBytes, h);
        if (std::memcmp(h, src + size - kTrailerBytes, 32u) != 0)
            return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, size - kTrailerBytes);
        return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, 8u);
    }
    if (version != MIYURA_SNAPSHOT_VERSION_V3) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 8u);
    if (size < kV3Min) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);                                // 5
    if (read_u32_le(src + 12u) != kV3Header) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 12u);
    if (read_u32_le(src + 16u) != MIYURA_ABI_MAJOR) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 16u);
    const uint64_t total = read_u64_le(src + 40u);
    const uint64_t base = read_u64_le(src + 48u);
    const uint32_t ext_count = read_u32_le(src + 56u);
    const uint64_t ext_bytes = read_u32_le(src + 60u);
    if (total != static_cast<uint64_t>(size)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 40u);
    if (base > total || ext_bytes > total || kV3Header + base + ext_bytes + kTrailerBytes > total)
        return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 40u);
    const uint64_t contacts = total - (kV3Header + base + ext_bytes + kTrailerBytes);
    const uint32_t flags = read_u32_le(src + 36u);
    if ((flags & ~kV3FlagSheetContacts) != 0u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 36u);
    if ((flags != 0u) != (contacts != 0u)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 40u);
    {                                                                                               // 6
        uint8_t h[32];
        sha256(src, size - kTrailerBytes, h);
        if (std::memcmp(h, src + size - kTrailerBytes, 32u) != 0)
            return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, size - kTrailerBytes);
    }
    if (read_u32_le(src + 32u) != kBaseLayoutVersion) return bad(MIYURA_ERR_UNSUPPORTED_VERSION, 32u);  // 7
    if (read_u32_le(src + 24u) != inst->profile_version) return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, 24u);  // 8
    if (read_u32_le(src + 28u) != inst->run_mode) return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, 28u);
    if (std::memcmp(src + 64u, inst->digests.topology, 32u) != 0)                                  // 9
        return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, 64u);
    if (base != inst->layout.persistent_bytes) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 48u);
    if (contacts != contact_area_bytes(inst)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 36u);
    if (std::memcmp(src + 96u, inst->digests.config, 32u) != 0)                                    // 10
        return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, 96u);

    // 11 (a) structure pass
    const size_t ext_start = kV3Header + static_cast<size_t>(base);
    const size_t ext_end = ext_start + static_cast<size_t>(ext_bytes);
    uint32_t entries = 0u;
    for (size_t x = ext_start; x < ext_end; ++entries) {
        if (ext_end - x < kEntryHead) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x, static_cast<int32_t>(entries));
        const uint64_t sb = read_u64_le(src + x + 16u);
        if (read_u32_le(src + x + 12u) != 0u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x, static_cast<int32_t>(entries));
        const uint64_t room = ext_end - x - kEntryHead;
        if (sb > room) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x, static_cast<int32_t>(entries));
        const size_t pad = static_cast<size_t>((8u - (sb & 7u)) & 7u);
        if (sb + pad > room) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x, static_cast<int32_t>(entries));
        const uint8_t* pp = src + x + kEntryHead + sb;
        for (size_t k = 0; k < pad; ++k)
            if (pp[k] != 0u) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x, static_cast<int32_t>(entries));
        x += kEntryHead + static_cast<size_t>(sb) + pad;
    }
    if (entries != ext_count) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, 56u);
    // (b) identity pass
    if (entries != inst->extensions.size()) return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, 56u);
    {
        size_t x = ext_start;
        for (uint32_t i = 0; i < entries; ++i) {
            if (read_u32_le(src + x) != inst->extensions[i].id ||
                read_u32_le(src + x + 4u) != inst->extensions[i].version)
                return bad(MIYURA_ERR_SNAPSHOT_MISMATCH, x, static_cast<int32_t>(i));
            const uint64_t sb = read_u64_le(src + x + 16u);
            x += kEntryHead + static_cast<size_t>(sb) + static_cast<size_t>((8u - (sb & 7u)) & 7u);
        }
    }
    // (c) each entry's state class and size are the ones the selection has. The id and version
    // matched in (b), and they fix both, so a difference is a self-contradicting entry: corrupt, not a mismatch.
    {
        size_t x = ext_start;
        for (uint32_t i = 0; i < entries; ++i) {
            const ExtSlot& s = inst->ext.slots[i];
            const uint64_t sb = read_u64_le(src + x + 16u);
            if (read_u32_le(src + x + 8u) != s.d->state_class)
                return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x + 8u, static_cast<int32_t>(i));
            if (sb != entry_state_bytes(s)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x + 16u, static_cast<int32_t>(i));
            x += kEntryHead + static_cast<size_t>(sb) + pad8(sb);
        }
    }

    const uint8_t* payload = src + kV3Header;                                                       // 12
    if (!validate_persistent_payload(inst->model, inst->layout, payload))
        return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, kV3Header + first_bad_field(inst->model, inst->layout, payload));
    const size_t extra = v3_extra_check(inst->model, inst->layout, payload);
    if (extra != SIZE_MAX) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, kV3Header + extra);
    {  // H-class content: the extension's own check, then its float fields
        size_t x = ext_start;
        for (uint32_t i = 0; i < entries; ++i) {
            const ExtSlot& s = inst->ext.slots[i];
            const uint64_t sb = entry_state_bytes(s);
            const uint8_t* st = src + x + kEntryHead;
            if (sb) {
                const uint32_t off = s.d->state_check ? s.d->state_check(inst->ext.param_ptr(s), st, s.state_bytes) : kNoObject;
                if (off != kNoObject) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x + kEntryHead + off, static_cast<int32_t>(i));
                if (s.d->state_finite && !s.d->state_finite(st, s.state_bytes))
                    return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, x + kEntryHead, static_cast<int32_t>(i));
            }
            x += kEntryHead + static_cast<size_t>(sb) + pad8(sb);
        }
    }

    const size_t n_sp = contacts ? inst->model.total_sheet_particles : 0u;  // the contact area starts at ext_end
    if (!check_f32_array_finite(src, ext_end, n_sp * 3u)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, ext_end);
    const size_t hits = ext_end + n_sp * sizeof(V3);
    for (size_t k = hits; k < ext_end + static_cast<size_t>(contacts); ++k)
        if (src[k] > (k < hits + n_sp ? 1u : 0u)) return bad(MIYURA_ERR_CORRUPT_SNAPSHOT, hits);

    std::memcpy(inst->block, payload, inst->layout.persistent_bytes);                              // 13
    if (contacts) {
        std::memcpy(inst->block + inst->layout.off_sheet_coll_norm, src + ext_end, n_sp * sizeof(V3));
        std::memcpy(inst->block + inst->layout.off_sheet_coll_hit, src + hits, n_sp);
    }
    {  // the snapshot's H replaces the instance's as a whole; S is clean after the call
        ExtRuntime& rt = inst->ext;
        size_t x = ext_start;
        for (uint32_t i = 0; i < entries; ++i) {
            const ExtSlot& s = rt.slots[i];
            const uint64_t sb = entry_state_bytes(s);
            if (sb) std::memcpy(rt.state_ptr(s), src + x + kEntryHead, static_cast<size_t>(sb));
            x += kEntryHead + static_cast<size_t>(sb) + pad8(sb);
        }
        if (!rt.scratch.empty()) std::memset(rt.scratch.data(), 0, rt.scratch.size() * sizeof(uint32_t));
    }
    if (out_format) *out_format = 3u;
    if (out_params_differ) *out_params_differ = std::memcmp(src + 128u, inst->digests.params, 32u) != 0;
    return MIYURA_OK;
}

uint32_t first_bad_field(const Model& m, const StateLayout& ly, const uint8_t* payload) {
    // Re-runs the checks one field at a time (only on the failure path).
    PersistentHeader hdr{};
    std::memcpy(&hdr, payload + ly.off_hdr, sizeof hdr);
    if (!is_finite_f32(hdr.accumulator_sec) || hdr.accumulator_sec < 0.0f ||
        !is_finite_f32(hdr.dt_dropped_total_sec) || hdr.dt_dropped_total_sec < 0.0f || hdr.initialized > 1u ||
        hdr.reserved0 != 0u)
        return static_cast<uint32_t>(ly.off_hdr);
    BaseField f[kBaseFieldMax];
    const uint32_t nf = base_state_fields(m, ly, f);
    for (uint32_t i = 1; i < nf; ++i) {
        if (f[i].elem_bytes == 1u) continue;
        if (!check_f32_array_finite(payload, f[i].offset, f[i].count * (f[i].elem_bytes / 4u)))
            return static_cast<uint32_t>(f[i].offset);
    }
    return 0u;
}

}  // namespace

MiyuraStatus query_snapshot_size(const MiyuraInstance* inst, size_t* out_bytes) {
    if (!inst || !out_bytes) return MIYURA_ERR_INVALID_ARG;
    *out_bytes = is_v2_compatible(inst) ? v2_size(inst) : v3_size(inst);
    return MIYURA_OK;
}

MiyuraStatus save_snapshot(const MiyuraInstance* inst, void* buf, size_t cap, size_t* out_written) {
    if (!inst || !buf) return MIYURA_ERR_INVALID_ARG;
    return is_v2_compatible(inst) ? save_v2(inst, buf, cap, out_written) : save_v3(inst, buf, cap, out_written);
}

MiyuraStatus load_snapshot(MiyuraInstance* inst, const void* buf, size_t size, ErrDetail* e, uint32_t* out_format,
                           bool* out_params_differ) {
    if (!inst || !buf) return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT);
    const uint8_t* src = static_cast<const uint8_t*>(buf);
    if (is_v2_compatible(inst)) {
        const MiyuraStatus st = load_v2(inst, src, size, e);
        if (st == MIYURA_OK) {
            if (out_format) *out_format = 2u;
            if (out_params_differ) *out_params_differ = false;  // model_v2 matched, so the parameters are the same
        }
        return st;
    }
    return load_v3(inst, src, size, e, out_format, out_params_differ);
}

size_t snapshot_ext_area_bytes(const MiyuraInstance* inst) { return is_v2_compatible(inst) ? 0u : ext_area_bytes(inst); }

}  // namespace miyura
