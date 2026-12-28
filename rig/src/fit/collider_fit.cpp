// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>

#include "fit/fit.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {

double seg_dist(const V3& p, const V3& a, const V3& b) {
    const V3 ab = b - a;
    const double l2 = dot3(ab, ab);
    double t = 0.0;
    if (l2 > 1.0e-18) t = clamp_d(dot3(p - a, ab) / l2, 0.0, 1.0);
    const V3 q = a + t * ab;
    return len3(p - q);
}

double zone_margin(uint32_t zone) {
    switch (zone) {
        case MIYURA_RIG_ZONE_LAYER_HEAD: return 0.004;
        case MIYURA_RIG_ZONE_LAYER_TORSO_LEG: return 0.004;
        case MIYURA_RIG_ZONE_LAYER_UPPER_ARM: return 0.003;
        default: return 0.001;  // FOREARM_HAND: skin-tight, within [0, 0.002] m
    }
}

double zone_r_max(uint32_t zone, double H) {
    // Per-zone anatomical upper bounds relative to character height H so wide garments/flared sleeves weighted
    // to arm/wrist bones cannot inflate forearm/hand capsules into oversized balloons.
    switch (zone) {
        case MIYURA_RIG_ZONE_LAYER_HEAD: return 0.085 * H;
        case MIYURA_RIG_ZONE_LAYER_TORSO_LEG: return 0.145 * H;
        case MIYURA_RIG_ZONE_LAYER_UPPER_ARM: return 0.040 * H;
        default: return 0.028 * H;  // FOREARM_HAND: real forearm / wrist radius, sleeves must not inflate it
    }
}

double quantile(std::vector<double>& d, double q) {
    std::sort(d.begin(), d.end());
    return d[static_cast<size_t>(q * static_cast<double>(d.size() - 1))];
}

// Flat torso test. kMidline: over 140 character models the trunk bones sit within 0.002 H of the midline and the legs
// start at 0.023 H. A wider limit takes in legs and leaves a short stub across them.
constexpr double kFlatLat = 1.25, kFlatUp = 1.20, kMidline = 0.01, kTrim = 0.05, kLatMinLen = 0.20;

// kShadow, kSegment, kHang, kLegMax, kFootDip and kFootMinR are fractions of H.
// kShadow: a helper sits on a body bone when the heads are this close. kSegment: the joint before a shadowed one is at
// least this far back (shorter relays are no limb segment). kAbove: share of that segment the helper's skin must lie
// back along to belong to it; only one model of the survey has such a helper. kHang: an excluded branch reaching this
// far is a garment, not a limb helper (over 50 character models the helpers reach 0.11 at most); only one model of the
// survey has a branch beyond it (a gun mount, 0.44).
// kFootLow: the zones pass keeps a foot head this low. kFootFar: the foot aims at the farthest tenth of its skin.
// kPelvisEnd: share of the radius the pelvis capsule ends are pulled in from its skin's width; 0.75 left fewer skirt
// roots inside and fewer vertices outside than a ball did, 0.5 buries more roots, 1 leaves the sides bare.
// kLegMax: the trunk's bound lets a wide garment skinned to a leg balloon it (median thigh 0.045, 95th percentile 0.055);
// only one model of the survey reaches the bound.
// kFootDip: how far a foot capsule may reach under the lowest vertex of its skin, less than the ground's own margin;
// with none the flat sole's edges stick out of the round shape. kFootMinR: the radius a low ankle still allows.
constexpr double kShadow = 0.005, kSegment = 0.05, kAbove = 0.25, kHang = 0.20;
constexpr double kFootLow = 0.25, kFootFar = 0.90, kPelvisEnd = 0.75, kLegMax = 0.065, kFootDip = 0.005, kFootMinR = 0.03;

V3 head_at(const Skeleton& sk, size_t b) { return v3(sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]); }

V3 vert_at(const SkinData& skin, size_t v) { return v3(skin.pos[3 * v], skin.pos[3 * v + 1], skin.pos[3 * v + 2]); }

uint32_t core_child_count(const Skeleton& sk, const BodyFrame& fr, size_t b) {
    uint32_t n = 0;
    for (uint32_t ch : sk.children[b]) n += fr.core[ch] ? 1u : 0u;
    return n;
}

bool is_foot(const Skeleton& sk, const BodyFrame& fr, size_t b) {
    return fr.core[b] && fr.zone[b] == MIYURA_RIG_ZONE_LAYER_TORSO_LEG && static_cast<int32_t>(b) != fr.hips &&
           core_child_count(sk, fr, b) == 0 && dot3(head_at(sk, b), fr.up) < fr.ymin + kFootLow * fr.H;
}

}  // namespace

std::vector<uint8_t> leg_bones(const Skeleton& sk, const BodyFrame& fr) {
    std::vector<uint8_t> leg(sk.bones.size(), 0);
    for (size_t f = 0; f < sk.bones.size(); ++f) {
        if (!is_foot(sk, fr, f)) continue;
        for (int32_t k = static_cast<int32_t>(f); k >= 0 && k != fr.hips; k = sk.bones[static_cast<size_t>(k)].parent) {
            const size_t b = static_cast<size_t>(k);
            if (core_child_count(sk, fr, b) >= 2) break;
            if (fr.core[b]) leg[b] = 1;
        }
    }
    return leg;
}

namespace {

// Whether the branch under b reaches farther than `limit` from b's head.
bool reaches(const Skeleton& sk, size_t b, double limit) {
    const V3 origin = head_at(sk, b);
    std::vector<uint32_t> stack{static_cast<uint32_t>(b)};
    while (!stack.empty()) {
        const size_t k = stack.back();
        stack.pop_back();
        const V3 tail = v3(sk.bones[k].tail[0], sk.bones[k].tail[1], sk.bones[k].tail[2]);
        if (len3(head_at(sk, k) - origin) > limit || len3(tail - origin) > limit) return true;
        for (uint32_t ch : sk.children[k]) stack.push_back(ch);
    }
    return false;
}

// The body bone each bone's skin counts for, -1 = none. Without adoption only excluded helpers walk up to a body bone.
// With it, a "shadow" bone (PMX deform legs, twist and toe helpers) that sits on a body bone hands its skin to that
// bone, wherever it hangs in the hierarchy. Skin of chain bones, and of everything below a chain root, counts for no
// body bone: it moves by itself. Nor does an excluded branch that hangs like a garment walk up. `dom` is the dominant
// bone per vertex (kNoBone = none).
std::vector<int32_t> body_bone_of(const Skeleton& sk, const SkinData& skin, const BodyFrame& fr,
                                  const std::vector<ChainTopo>& chains, const std::vector<uint32_t>& dom, bool adopt) {
    const size_t n = sk.bones.size();
    const double H = fr.H;
    std::vector<uint8_t> sim(n, 0);
    for (const ChainTopo& c : chains)
        if (!c.bones.empty()) sim[c.bones[0]] = 1;
    std::vector<uint32_t> depth(n, 0), cores;
    for (uint32_t b : sk.topo) {
        const int32_t p = sk.bones[b].parent;
        if (p >= 0) {
            depth[b] = depth[static_cast<size_t>(p)] + 1u;
            if (sim[static_cast<size_t>(p)]) sim[b] = 1;
        }
        if (fr.core[b]) cores.push_back(b);
    }
    std::vector<uint8_t> carries(n, 0);  // something simulated hangs below
    for (size_t t = n; t-- > 0;) {
        const uint32_t b = sk.topo[t];
        const int32_t p = sk.bones[b].parent;
        if (p >= 0 && (sim[b] || carries[b])) carries[static_cast<size_t>(p)] = 1;
    }
    std::vector<V3> sum(n);
    std::vector<uint32_t> count(n, 0);
    for (size_t v = 0; v < dom.size(); ++v) {
        if (dom[v] == kNoBone) continue;
        sum[dom[v]] = sum[dom[v]] + vert_at(skin, v);
        ++count[dom[v]];
    }

    std::vector<int32_t> shadow(n, -1), owner(n, -1);
    for (uint32_t b : sk.topo) {
        const int32_t p = sk.bones[b].parent;
        if (fr.core[b]) {
            owner[b] = static_cast<int32_t>(b);
            continue;
        }
        const bool walks = p >= 0 && (fr.excluded[b] || (!adopt && !fr.hung.empty() && fr.hung[b]));
        if (!adopt) {
            if (walks) owner[b] = owner[static_cast<size_t>(p)];
            continue;
        }
        if (sim[b]) continue;
        const V3 head = head_at(sk, b);
        // Several body bones can share a joint (a waist-cancel relay and the thigh); the deepest one carries the limb.
        int32_t best = -1;
        for (uint32_t c : cores)
            if (len3(head_at(sk, c) - head) < kShadow * H && (best < 0 || depth[c] > depth[static_cast<size_t>(best)]))
                best = static_cast<int32_t>(c);
        // A bone that anchors chains at the pelvis or another fork is where a skirt or cape hangs, not a shadow.
        if (best >= 0 && carries[b] && (best == fr.hips || core_child_count(sk, fr, static_cast<size_t>(best)) >= 2))
            best = -1;
        // A helper can sit on a joint and skin the segment that ends there (a shin bone rooted at the ankle).
        if (best >= 0 && count[b] > 0) {
            const V3 joint = head_at(sk, static_cast<size_t>(best));
            int32_t u = sk.bones[static_cast<size_t>(best)].parent;
            while (u >= 0 && !(fr.core[static_cast<size_t>(u)] && len3(head_at(sk, static_cast<size_t>(u)) - joint) >= kSegment * H))
                u = sk.bones[static_cast<size_t>(u)].parent;
            if (u >= 0) {
                const V3 seg = head_at(sk, static_cast<size_t>(u)) - joint;
                const V3 off = (1.0 / static_cast<double>(count[b])) * sum[b] - joint;
                const double t = dot3(off, seg) / dot3(seg, seg);
                if (t > kAbove && len3(off - t * seg) < t * len3(seg)) best = u;  // within 45 degrees of the segment
            }
        }
        // Toe helpers hang below a foot's shadow without sitting on any body bone.
        if (best < 0 && p >= 0) {
            const int32_t s = shadow[static_cast<size_t>(p)];
            if (s >= 0 && is_foot(sk, fr, static_cast<size_t>(s))) best = s;
        }
        shadow[b] = best;
        if (best >= 0) owner[b] = best;
        else if (walks && !reaches(sk, b, kHang * H)) owner[b] = owner[static_cast<size_t>(p)];
    }
    return owner;
}

// Point a foot at its farthest skin at or below the ankle, so the ball and toes are covered whatever the tail says.
// Skin above the ankle (a boot shaft) is left out, so the axis cannot point up. False: too little skin to aim with.
bool aim_foot(const std::vector<V3>& pts, const BodyFrame& fr, double q, Collider& c) {
    std::vector<V3> below;
    std::vector<double> reach;
    for (const V3& p : pts)
        if (dot3(p - c.a, fr.up) <= 0.0) {
            below.push_back(p);
            reach.push_back(len3(p - c.a));
        }
    if (below.size() < 8) return false;
    const double cut = quantile(reach, kFootFar);
    V3 sum;
    size_t count = 0;
    for (const V3& p : below)
        if (len3(p - c.a) >= cut) {
            sum = sum + p;
            ++count;
        }
    const V3 tip = (1.0 / static_cast<double>(count)) * sum;
    const double len = len3(tip - c.a);
    if (len < 0.02 * fr.H) return false;
    std::vector<double> dist;
    dist.reserve(below.size());
    for (const V3& p : below) dist.push_back(seg_dist(p, c.a, tip));
    const double r = quantile(dist, q);
    c.b = c.a + (max_d(len - 0.5 * r, 0.0) / len) * (tip - c.a);  // the round end covers the rest of the toes
    return true;
}

// The radius of an aimed foot also covers a boot shaft and could reach far under the sole. Bound it by the ankle's height
// and raise whichever end of the axis sits lower than the radius above the sole (the ankle end stays the higher one).
void rest_on_sole(const std::vector<V3>& pts, const BodyFrame& fr, Collider& c) {
    double sole = dot3(pts[0], fr.up);
    for (const V3& p : pts) sole = min_d(sole, dot3(p, fr.up));
    sole -= kFootDip * fr.H;
    c.fit_radius = min_d(c.fit_radius, max_d(dot3(c.a, fr.up) - sole, kFootMinR * fr.H));
    for (V3* end : {&c.a, &c.b}) {
        const double low = sole + c.fit_radius - dot3(*end, fr.up);
        if (low > 0.0) *end = *end + low * fr.up;
    }
}

// A trunk piece's cloud seen along the body's side axis: trimmed extents (lat l, up u, forward f), the middle of its
// up / forward section and the radius about that middle.
struct Section {
    double l0, l1, u0, u1, f0, f1, r;
    V3 centre;
};

Section cross_section(const std::vector<V3>& pts, const BodyFrame& fr, double q) {
    const V3 fwd = norm3(cross3(fr.lat, fr.up), v3(0.0, 0.0, 1.0));
    const size_t n = pts.size();
    std::vector<double> L(n), U(n), F(n);
    for (size_t i = 0; i < n; ++i) {
        L[i] = dot3(pts[i], fr.lat);
        U[i] = dot3(pts[i], fr.up);
        F[i] = dot3(pts[i], fwd);
    }
    std::vector<double> Ls(L), Us(U), Fs(F);
    Section s{};
    s.l0 = quantile(Ls, kTrim), s.l1 = quantile(Ls, 1.0 - kTrim);
    s.u0 = quantile(Us, kTrim), s.u1 = quantile(Us, 1.0 - kTrim);
    s.f0 = quantile(Fs, kTrim), s.f1 = quantile(Fs, 1.0 - kTrim);
    const double uc = 0.5 * (s.u0 + s.u1), fc = 0.5 * (s.f0 + s.f1);
    std::vector<double> d(n);
    for (size_t i = 0; i < n; ++i) d[i] = std::sqrt((U[i] - uc) * (U[i] - uc) + (F[i] - fc) * (F[i] - fc));
    s.r = quantile(d, q);
    s.centre = uc * fr.up + fc * fwd;
    return s;
}

// The pelvis has no single body child to run to and its own tail can point anywhere (to the head, say), so the capsule
// comes from its skin alone and lies across the body, hip to hip. Returns the radius.
double fit_pelvis(const std::vector<V3>& pts, const BodyFrame& fr, double q, Collider& c) {
    const Section s = cross_section(pts, fr, q);
    const double half = max_d(0.5 * (s.l1 - s.l0) - kPelvisEnd * s.r, 0.0);  // 0: a ball
    const V3 mid = s.centre + (0.5 * (s.l0 + s.l1)) * fr.lat;
    c.a = mid - half * fr.lat;
    c.b = mid + half * fr.lat;
    c.bone_b = -1;
    return s.r;
}

// Flat, wide trunk piece on the midline (an upper chest): its cloud is wider across than deep and tall, so a capsule
// along the bone axis must take the half width as radius and stands far off the back and the belly. A capsule
// across the body (lat axis through the cloud centre, radius from the up / forward section) follows the back.
// Returns false, leaving c alone, when the piece is not flat or the lateral capsule is not slimmer.
bool fit_lateral(const std::vector<V3>& pts, const BodyFrame& fr, double q, Collider& c, double& r_axial) {
    const Section s = cross_section(pts, fr, q);
    if (!(s.l1 - s.l0 > kFlatLat * (s.f1 - s.f0) && s.l1 - s.l0 > kFlatUp * (s.u1 - s.u0))) return false;
    const double r = s.r;
    const double a = s.l0 + r, b = s.l1 - r;
    if (!(r < r_axial) || !(b - a >= kLatMinLen * r)) return false;  // a ball is no better than the axial capsule
    c.a = s.centre + a * fr.lat;
    c.b = s.centre + b * fr.lat;
    c.bone_b = -1;
    r_axial = r;
    return true;
}

}  // namespace

void fit_colliders(const Skeleton& sk, const SkinData& skin, const BodyFrame& fr, const std::vector<ChainTopo>& chains,
                   bool v2_asset, std::vector<Collider>& out) {
    out.clear();
    if (!fr.human) return;
    const size_t n = sk.bones.size();
    const double H = fr.H;
    const double r_min = 0.012 * H;

    // collider axis per core bone
    std::vector<int32_t> col_of(n, -1);
    for (uint32_t b : sk.topo) {
        if (!fr.core[b]) continue;
        Collider c;
        c.bone_a = static_cast<int32_t>(b);
        c.zone = fr.zone[b];
        const Bone& bb = sk.bones[b];
        c.a = v3(bb.head[0], bb.head[1], bb.head[2]);
        V3 tip = v3(bb.tail[0], bb.tail[1], bb.tail[2]);
        // a single core child continues the axis to its head
        uint32_t core_children = 0, core_child = kNoBone;
        for (uint32_t ch : sk.children[b])
            if (fr.core[ch]) {
                ++core_children;
                core_child = ch;
            }
        double len = bb.length;
        const V3 child_head = core_children == 1 ? v3(sk.bones[core_child].head[0], sk.bones[core_child].head[1],
                                                      sk.bones[core_child].head[2])
                                                 : c.a;
        const bool same_zone = core_children == 1 && fr.zone[core_child] == c.zone;
        if (same_zone || (core_children == 1 && len3(child_head - c.a) > 0.02 * H)) {
            // The limb runs to the single core child's head whatever the bone's own tail says (FBX / VRM tails often
            // point along a local axis, e.g. an upper arm whose tail points up). Across a zone border the capsule
            // stays on this bone alone: the child's head is fixed in this bone's frame.
            tip = child_head;
            if (same_zone) c.bone_b = static_cast<int32_t>(core_child);
        } else if (bb.tail_unknown || len < 0.02 * H) {
            // TODO: a hand still trusts its own tail (FBX / VRM tails point along a local axis), and so do the pelvis
            // and feet of v2 assets and of models with too little skin there.
            tip = c.a + (0.06 * H) * fr.up;
        } else if (core_children == 0) {
            // Clamp extrapolated terminal bone tails (e.g. FBX foot bones without toes) so they do not extend underground.
            const double ya = dot3(c.a, fr.up), yb = dot3(tip, fr.up);
            if (yb < fr.ymin - 0.02 * H && ya > fr.ymin && (ya - yb) > 1.0e-6) {
                const double t = clamp_d((ya - fr.ymin) / (ya - yb), 0.0, 1.0);
                tip = c.a + t * (tip - c.a);
            }
        }
        c.b = tip;
        col_of[b] = static_cast<int32_t>(out.size());
        out.push_back(c);
    }

    // gather the skin vertices of each collider
    std::vector<std::vector<V3>> cloud(out.size());
    if (skin.valid) {
        std::vector<uint32_t> dom(skin.vertex_count, kNoBone);
        for (uint32_t v = 0; v < skin.vertex_count; ++v) {
            float best_w = 0.25f;
            for (uint32_t k = skin.offsets[v]; k < skin.offsets[v + 1]; ++k)
                if (skin.weights[k] >= best_w) {
                    best_w = skin.weights[k];
                    dom[v] = skin.bones[k];
                }
        }
        const std::vector<int32_t> owner = body_bone_of(sk, skin, fr, chains, dom, !v2_asset);
        for (uint32_t v = 0; v < skin.vertex_count; ++v) {
            if (dom[v] == kNoBone) continue;
            const int32_t b = owner[dom[v]];
            if (b < 0 || col_of[static_cast<size_t>(b)] < 0) continue;
            cloud[static_cast<size_t>(col_of[static_cast<size_t>(b)])].push_back(vert_at(skin, v));
        }
    }
    const std::vector<uint8_t> leg = leg_bones(sk, fr);
    for (size_t i = 0; i < out.size(); ++i) {
        Collider& c = out[i];
        const std::vector<V3>& pts = cloud[i];
        const double q = c.zone == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND ? 0.35 : 0.85;
        const size_t bone = static_cast<size_t>(c.bone_a);
        const bool aimed = !v2_asset && pts.size() >= 8 && is_foot(sk, fr, bone) && aim_foot(pts, fr, q, c);
        double r;
        if (pts.size() >= 8) {
            std::vector<float> d;
            d.reserve(pts.size());
            for (const V3& p : pts) d.push_back(static_cast<float>(seg_dist(p, c.a, c.b)));
            std::sort(d.begin(), d.end());
            // Forearm / hand: flared sleeves weighted to the arm sit outside the limb, so P35 tracks the limb surface.
            // Upper arm, head and torso / legs: P85, the sleeve surface is what hair and ribbons must stay out of.
            // TODO: strands over the shoulders now rest on the sleeve, about a node radius off the mesh, where they used
            // to sink into it, so long hair floats about 10 mm further out at rest.
            const size_t k = static_cast<size_t>(q * static_cast<double>(d.size() - 1));
            r = static_cast<double>(d[k]);
            c.source = MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT;
            const double mid = fr.hips >= 0 ? dot3(v3(sk.bones[static_cast<size_t>(fr.hips)].head[0],
                                                      sk.bones[static_cast<size_t>(fr.hips)].head[1],
                                                      sk.bones[static_cast<size_t>(fr.hips)].head[2]), fr.lat)
                                            : 0.0;
            if (!v2_asset && c.bone_a == fr.hips && core_child_count(sk, fr, bone) != 1)
                r = fit_pelvis(pts, fr, q, c);
            else if (c.zone == MIYURA_RIG_ZONE_LAYER_TORSO_LEG && std::fabs(dot3(c.a, fr.lat) - mid) < kMidline * H)
                fit_lateral(pts, fr, q, c, r);
        } else {
            r = 0.18 * len3(c.b - c.a);
            c.source = MIYURA_RIG_COLLIDER_SOURCE_BONE_FIT;
        }
        c.fit_radius = clamp_d(r, r_min, !v2_asset && leg[bone] ? kLegMax * H : zone_r_max(c.zone, H));
        if (aimed) rest_on_sole(pts, fr, c);
        c.margin = zone_margin(c.zone);
        c.effective = c.fit_radius + c.margin;
        c.core_flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
        if (c.zone == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND || c.zone == MIYURA_RIG_ZONE_LAYER_UPPER_ARM)
            c.core_flags |= MIYURA_COLL_FLAG_SWEPT_CCD;
        if (!v2_asset && leg[bone]) c.core_flags |= MIYURA_COLL_FLAG_LEG;
    }
}

}  // namespace miyura_rig
