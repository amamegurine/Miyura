// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

// Thin host glue over the public Rig ABI 2.x header (miyura_rig/miyura_rig.h). Engine-independent on purpose: no Unreal
// includes, no Core ABI, no rig internals. It owns the rig context + session, converts nothing itself (the library does all
// axis / unit / handedness work through MiyuraRigHostConvention) and keeps every per-frame buffer pre-allocated so that the
// step path performs no heap allocation.

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "miyura_rig/miyura_rig.h"

namespace MiyuraHost
{
	// Core time policies (numeric values of the core ABI enum; the glue never includes the core header).
	constexpr uint32_t kTimeFixed60 = 0u;
	constexpr uint32_t kTimeSubstepFixed = 1u;
	constexpr uint32_t kTimeVariableDtClamped = 2u;

	constexpr uint32_t kBodyKindSheet = 1u;

	/** The library computes only in the default floating-point mode (round to nearest, FTZ / DAZ off) and refuses otherwise.
	 *  Unreal turns FTZ / DAZ on for its threads, so every call into the library sets the default for its duration and hands
	 *  the caller's mode back. */
	class FpGuard
	{
	public:
#if defined(_MSC_VER)
		FpGuard()
		{
			unsigned int now = 0u;
			_controlfp_s(&saved_, 0u, 0u);
			_controlfp_s(&now, _RC_NEAR | _DN_SAVE, _MCW_RC | _MCW_DN);
		}
		~FpGuard()
		{
			unsigned int now = 0u;
			_controlfp_s(&now, saved_, _MCW_RC | _MCW_DN);
		}
#else
		FpGuard() {}
#endif
		FpGuard(const FpGuard&) = delete;
		FpGuard& operator=(const FpGuard&) = delete;

	private:
#if defined(_MSC_VER)
		unsigned int saved_ = 0u;
#endif
	};

	/** Core records reached through the rig 2.1 session queries (layout of the core header, which the glue does not include). */
	struct InstanceIdentityRecord
	{
		uint32_t struct_size, profile_version, run_mode, snapshot_format, state_layout_version, extension_count, flags, reserved0;
	};
	struct DigestRecord
	{
		uint32_t struct_size, flags, reserved0[2];
		uint8_t model_v2[32], topology[32], config[32], params[32];
	};
	static_assert(sizeof(InstanceIdentityRecord) == 32 && sizeof(DigestRecord) == 144, "core identity / digest layout");

	/** The library this glue is written for: Rig ABI 2.1 at the header's patch, on core ABI 2.1 or later (same major). */
	inline bool LibraryMeetsHeader(const MiyuraRigVersionInfo& v)
	{
		return v.abi_major == MIYURA_RIG_ABI_MAJOR && v.core_abi_major == 2u && v.core_abi_minor >= 1u &&
		       (v.abi_minor > MIYURA_RIG_ABI_MINOR || (v.abi_minor == MIYURA_RIG_ABI_MINOR && v.patch >= MIYURA_RIG_PATCH));
	}

	inline std::string VersionText(const MiyuraRigVersionInfo& v)
	{
		char t[96];
		std::snprintf(t, sizeof t, "Rig ABI %u.%u.%u (core ABI %u.%u)", v.abi_major, v.abi_minor, v.patch, v.core_abi_major, v.core_abi_minor);
		return t;
	}

	// ---- feel sliders of a chain preset, the same four as in the Blender panel (hosts/blender/miyura_blender/tiers.py)

	/** The preset fields the sliders stand for; the defaults are those of a preset that does not give them */
	struct FeelFields
	{
		double stiffness = 13.42;  // chain.stiffness_rate, 1/s
		double damping = 6.32;     // chain.damping_rate, 1/s
		double gravity = 1.0;      // chain.gravity_scale
		double inertia = 1.0;      // chain.root_linear_inertia_scale
		double cone = 0.0;         // nodes.cone_limit_rad, 0 = no limit
		double softness = 0.0;     // chain.angle_limit_softness
	};

	/** Slider positions 0 .. 1 and the swing step (0 small, 1 medium, 2 large). custom*: the preset holds values the slider cannot
	 *  give; it shows the nearest position and overwrites them once it is moved. */
	struct FeelSliders
	{
		double soft = 0.0;
		double settle = 0.0;
		double floaty = 0.0;
		int32_t swing = 0;
		bool customSoft = false;
		bool customSettle = false;
		bool customFloat = false;
		bool customSwing = false;
	};

	inline double FeelRound(double v) { return std::floor(v * 1.0e4 + 0.5) * 1.0e-4; }
	inline double FeelClamp(double v) { return std::min(1.0, std::max(0.0, v)); }
	inline double FeelCone(int32_t swing) { return swing <= 0 ? 0.5 : (swing == 1 ? 0.7 : 1.0); }
	constexpr double kFeelPeriodMin = 0.18, kFeelPeriodMax = 1.2, kFeelTwoPi = 6.283185307179586, kFeelSoftness = 0.6;

	inline FeelSliders SlidersOf(const FeelFields& f)
	{
		const double eps = 1.0e-3;
		const double omega = std::max(f.stiffness, 1.0e-6);
		const double soft = std::log((kFeelTwoPi / omega) / kFeelPeriodMin) / std::log(kFeelPeriodMax / kFeelPeriodMin);
		const double settle = (f.damping / (2.0 * omega) - 0.5) / 0.5;
		const double floaty = (1.0 - f.gravity) / 0.6;
		auto out = [eps](double v) { return !(v >= -eps && v <= 1.0 + eps); };
		FeelSliders s;
		s.soft = FeelClamp(soft);
		s.settle = FeelClamp(settle);
		s.floaty = FeelClamp(floaty);
		for (int32_t k = 1; k < 3; ++k)
		{
			if (std::fabs(FeelCone(k) - f.cone) < std::fabs(FeelCone(s.swing) - f.cone))
			{
				s.swing = k;
			}
		}
		s.customSoft = out(soft);
		s.customSettle = out(settle);
		s.customFloat = out(floaty) || std::fabs(0.5 + 0.5 * s.floaty - f.inertia) > eps;
		s.customSwing = std::fabs(FeelCone(s.swing) - f.cone) > eps || std::fabs(f.softness - kFeelSoftness) > eps;
		return s;
	}

	/** Swing period 0.18 .. 1.2 s, log scale; the damping ratio stays */
	inline void SetFeelSoft(FeelFields& f, double soft)
	{
		const double zeta = f.damping / (2.0 * std::max(f.stiffness, 1.0e-6));
		f.stiffness = FeelRound(kFeelTwoPi / (kFeelPeriodMin * std::pow(kFeelPeriodMax / kFeelPeriodMin, FeelClamp(soft))));
		f.damping = FeelRound(2.0 * zeta * f.stiffness);
	}
	/** Damping ratio 0.5 .. 1 */
	inline void SetFeelSettle(FeelFields& f, double settle) { f.damping = FeelRound(2.0 * (0.5 + 0.5 * FeelClamp(settle)) * f.stiffness); }
	/** Gravity 1 .. 0.4 together with the root's inertia 0.5 .. 1 */
	inline void SetFeelFloat(FeelFields& f, double floaty)
	{
		f.gravity = FeelRound(1.0 - 0.6 * FeelClamp(floaty));
		f.inertia = FeelRound(0.5 + 0.5 * FeelClamp(floaty));
	}
	inline void SetFeelSwing(FeelFields& f, int32_t swing)
	{
		f.cone = FeelCone(swing);
		f.softness = kFeelSoftness;
	}

	/** One slider's fields taken from another preset (slider 0 soft, 1 settle, 2 float, 3 swing); the other sliders stay */
	inline void CopyFeel(FeelFields& f, const FeelFields& from, int slider)
	{
		const double zeta = (slider == 1 ? from.damping / std::max(from.stiffness, 1.0e-6) : f.damping / std::max(f.stiffness, 1.0e-6));
		if (slider == 0)
		{
			f.stiffness = from.stiffness;
		}
		if (slider <= 1)
		{
			f.damping = FeelRound(zeta * f.stiffness);
		}
		if (slider == 2)
		{
			f.gravity = from.gravity;
			f.inertia = from.inertia;
		}
		if (slider == 3)
		{
			f.cone = from.cone;
			f.softness = from.softness;
		}
	}
	inline bool SameFeel(const FeelFields& a, const FeelFields& b, int slider)
	{
		FeelFields c = a;
		CopyFeel(c, b, slider);
		auto near = [](double x, double y) { return std::fabs(x - y) < 2.0e-4; };
		return near(c.stiffness, a.stiffness) && near(c.damping, a.damping) && near(c.gravity, a.gravity) && near(c.inertia, a.inertia) &&
		       near(c.cone, a.cone) && near(c.softness, a.softness);
	}

	/** schema_version of a document as miyura_rig_inspect_asset reports it (1, 2, 3; 0 = unknown or not JSON). */
	inline uint32_t AssetSchemaVersion(const std::string& text)
	{
		size_t n = 0;
		if (miyura_rig_inspect_asset(text.data(), text.size(), nullptr, 0, &n) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
		{
			return 0u;
		}
		std::string rep(n + 1u, '\0');
		if (miyura_rig_inspect_asset(text.data(), text.size(), &rep[0], rep.size(), &n) != MIYURA_RIG_OK)
		{
			return 0u;
		}
		const char* key = "\"schema_version\":";
		const size_t at = rep.find(key);
		return at == std::string::npos ? 0u : static_cast<uint32_t>(rep[at + std::strlen(key)] - '0');
	}

	/** Result of a library call: status + detailed error record. */
	struct Failure
	{
		MiyuraRigStatus status = MIYURA_RIG_OK;
		uint32_t code = 0;
		std::string message;
		bool Ok() const { return status == MIYURA_RIG_OK; }
		std::string Describe() const
		{
			if (Ok())
			{
				return "ok";
			}
			char head[64];
			std::snprintf(head, sizeof head, "status %d code %u: ", static_cast<int>(status), code);
			return std::string(head) + message;
		}
	};

	inline MiyuraRigError NewError()
	{
		MiyuraRigError e;
		std::memset(&e, 0, sizeof e);
		e.struct_size = sizeof e;
		return e;
	}

	inline Failure MakeFailure(MiyuraRigStatus st, const MiyuraRigError& e, const char* stage)
	{
		Failure f;
		f.status = st;
		f.code = e.code;
		f.message = stage;
		size_t n = 0;
		while (n < sizeof e.message && e.message[n] != '\0')
		{
			++n;
		}
		if (n > 0)
		{
			f.message += ": ";
			f.message.append(e.message, n);
		}
		size_t m = 0;
		while (m < sizeof e.path && e.path[m] != '\0')
		{
			++m;
		}
		if (m > 0)
		{
			f.message += " @";
			f.message.append(e.path, m);
		}
		return f;
	}

	inline Failure Custom(uint32_t code, const std::string& text)
	{
		Failure f;
		f.status = MIYURA_RIG_ERR_INVALID_ARGUMENT;
		f.code = code;
		f.message = text;
		return f;
	}

	/** Result of a 0.1.1 migration: the migrated text (empty on failure) and the miyura.migration/1 report. */
	struct Migration
	{
		Failure failure;
		std::string text;
		std::string report;
	};

	/** 0.1.1 presets (rules == false) or naming rules (rules == true), schema_version 1 -> 2 */
	inline Migration MigrateDocument(const std::string& v1, bool rules)
	{
		const FpGuard fp;
		Migration m;
		MiyuraRigError err = NewError();
		size_t n = 0, r = 0;
		auto call = [&](char* o, size_t c, char* rp, size_t rc) {
			err = NewError();
			return rules ? miyura_rig_migrate_rules(v1.data(), v1.size(), o, c, &n, rp, rc, &r, &err)
			             : miyura_rig_migrate_presets(v1.data(), v1.size(), o, c, &n, rp, rc, &r, &err);
		};
		MiyuraRigStatus st = call(nullptr, 0, nullptr, 0);
		if (st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
		{
			std::string rep(r + 1u, '\0');
			call(nullptr, 0, &rep[0], rep.size());
			rep.resize(r);
			m.report = rep;
			m.failure = MakeFailure(st, err, rules ? "migrate_rules" : "migrate_presets");
			return m;
		}
		std::string out(n + 1u, '\0'), rep(r + 1u, '\0');
		if ((st = call(&out[0], out.size(), &rep[0], rep.size())) != MIYURA_RIG_OK)
		{
			m.failure = MakeFailure(st, err, rules ? "migrate_rules" : "migrate_presets");
			return m;
		}
		out.resize(n);
		rep.resize(r);
		m.text.swap(out);
		m.report.swap(rep);
		return m;
	}

	/** Unreal convention: left-handed Z-up, centimetres, FMatrix memory (translation in elements 12..14 = column-major in the
	 *  library's terms), doubles, xyzw quaternions, output rotations relative to the parent's current pose. axis_map swaps Y and Z:
	 *  authority X = Unreal X, authority Y (up) = Unreal Z, authority Z = Unreal Y, the right-handed +Y-up frame of the authority
	 *  space (det = -1 is a legal axis map; the library conjugates rotations accordingly). An asset written by another host
	 *  (Blender: Z-up -> Y-up) therefore binds here in the same authority coordinates. */
	inline MiyuraRigHostConvention UnrealConvention(const double referenceOrigin[3] = nullptr, uint32_t boneAxis = MIYURA_RIG_AXIS_PLUS_X)
	{
		MiyuraRigHostConvention c;
		std::memset(&c, 0, sizeof c);
		c.struct_size = sizeof c;
		c.matrix_order = MIYURA_RIG_MATRIX_COLUMN_MAJOR;
		c.element_type = MIYURA_RIG_ELEMENT_FLOAT64;
		c.quat_order = MIYURA_RIG_QUAT_XYZW;
		c.bone_axis = boneAxis;
		c.output_rotation_ref = MIYURA_RIG_OUTPUT_REL_PARENT_POSE;
		c.axis_map[0] = 1.0;
		c.axis_map[5] = 1.0;
		c.axis_map[7] = 1.0;
		c.unit_scale = 0.01;
		if (referenceOrigin)
		{
			for (int k = 0; k < 3; ++k)
			{
				c.reference_origin[k] = referenceOrigin[k];
			}
		}
		return c;
	}

	/** Rest data of a skeleton in component space (FMatrix memory layout, centimetres). */
	struct SkeletonData
	{
		std::vector<std::string> names;
		std::vector<int32_t> parents;
		std::vector<uint32_t> flags;
		std::vector<double> restMatrices;  // N x 16
		std::vector<double> heads;         // N x 3
		std::vector<double> tails;         // N x 3
		size_t Count() const { return names.size(); }
	};

	/** Tails are the first child's head; leaves extend their parent's segment and get IS_END (used only without a skin, see
	 *  RigRuntime::LoadSkeleton). */
	inline void FillTails(const std::vector<int32_t>& parents, const std::vector<double>& heads, std::vector<double>& tails,
	                      std::vector<uint32_t>& flags)
	{
		const size_t n = parents.size();
		tails.assign(n * 3u, 0.0);
		flags.assign(n, 0u);
		std::vector<int32_t> firstChild(n, -1);
		for (size_t i = 0; i < n; ++i)
		{
			const int32_t p = parents[i];
			if (p >= 0 && static_cast<size_t>(p) < n && firstChild[static_cast<size_t>(p)] < 0)
			{
				firstChild[static_cast<size_t>(p)] = static_cast<int32_t>(i);
			}
		}
		for (size_t i = 0; i < n; ++i)
		{
			const double* h = &heads[i * 3u];
			double* t = &tails[i * 3u];
			if (firstChild[i] >= 0)
			{
				const double* c = &heads[static_cast<size_t>(firstChild[i]) * 3u];
				t[0] = c[0];
				t[1] = c[1];
				t[2] = c[2];
				continue;
			}
			flags[i] |= MIYURA_RIG_BONE_IS_END;
			double d[3] = {0.0, 0.0, 1.0};
			const int32_t p = parents[i];
			if (p >= 0 && static_cast<size_t>(p) < n)
			{
				const double* ph = &heads[static_cast<size_t>(p) * 3u];
				d[0] = h[0] - ph[0];
				d[1] = h[1] - ph[1];
				d[2] = h[2] - ph[2];
			}
			if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < 1e-18)
			{
				d[0] = 0.0;
				d[1] = 0.0;
				d[2] = 1.0;
			}
			t[0] = h[0] + d[0];
			t[1] = h[1] + d[1];
			t[2] = h[2] + d[2];
		}
	}

	/** Optional skinning (zone classification + collider fitting). Weights are CSR; positions in host units. */
	struct SkinData
	{
		std::vector<double> positions;  // V x 3
		std::vector<uint32_t> weightOffsets;
		std::vector<uint32_t> weightBones;
		std::vector<float> weights;
		size_t VertexCount() const { return positions.size() / 3u; }
	};

	struct ChainOverride
	{
		std::string rootBone;
		std::string presetName;  // empty = keep
		int32_t collision = -1;  // -1 keep, 0 off, 1 on
	};

	// Collision primitive kinds (numeric values of the core MIYURA_COLLIDER_* the rig takes; ellipsoids are refused).
	constexpr uint32_t kColliderSphere = 0u;
	constexpr uint32_t kColliderCapsule = 1u;
	constexpr uint32_t kColliderTaperedCapsule = 2u;
	constexpr uint32_t kColliderBox = 4u;
	constexpr uint32_t kColliderPlane = 5u;

	/** Extension mode of the build (MIYURA_RIG_EXT_MODE_INHERIT / OFF / ON) */
	struct ExtensionSetting
	{
		uint32_t id = 0;
		uint32_t mode = MIYURA_RIG_EXT_MODE_INHERIT;
	};

	/** Instance-level extension field (X2 / X9 iteration counts, X9 repulsion stiffness) */
	struct ExtensionParam
	{
		uint32_t id = 0;
		std::string name;
		std::vector<float> values;
	};

	/** Collider override by bone names (boneB empty: a single-bone collider); flags are the rig's override flags */
	struct ColliderOverrideSpec
	{
		std::string boneA;
		std::string boneB;
		uint32_t zoneMask = 0;
		uint32_t flags = 0;
		float radius = 0.0f;  // host units
		float margin = 0.0f;  // host units
	};

	/** Per-chain static collision filter, by chain root bone name; flags are the rig's chain filter flags */
	struct ChainFilterSpec
	{
		std::string root;
		uint32_t flags = 0;
		uint32_t layerMask = 0;
		uint64_t nodeExcludeMask = 0;
	};

	/** X5 reference bone of a chain (bone empty: none) */
	struct ReferenceBoneSpec
	{
		std::string root;
		std::string bone;
	};

	/** Declared X2 link between two chains, by root bone names */
	struct X2LinkSpec
	{
		std::string rootA;
		std::string rootB;
		uint32_t firstDepth = 1;
		uint32_t pairCount = 1;
		float stiffness = 1.0f;
		float maxStretchRatio = 1.1f;
	};

	/** Native collision primitive: on a bone (HOST source), or in the world when bone is empty (WORLD source, static).
	 *  local: primitive frame relative to the bone's rest matrix (world: a world matrix), FMatrix memory layout, host units. */
	struct ColliderSpec
	{
		std::string bone;
		uint32_t kind = kColliderSphere;
		uint32_t layerMask = 0;  // 0 = the rig's zone of the bone (world: every zone)
		double local[16] = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
		double p0[3] = {0.0, 0.0, 0.0};
		double p1[3] = {0.0, 0.0, 0.0};
		double radii[3] = {0.0, 0.0, 0.0};
		float surfaceFriction = 0.0f;
		float barrierWidth = 0.0f;
		float barrierStiffness = 0.0f;
		float oneSidedMargin = 0.0f;
	};

	/** Core MiyuraFrameStats (192 B; the glue does not include the core header) */
	struct FrameStatsRecord
	{
		uint32_t struct_size;
		int32_t body_index;
		uint32_t body_kind;
		uint32_t substeps_executed;
		uint64_t total_steps_completed;
		uint32_t saturation_mask;
		uint32_t hit_counts[8];
		uint32_t residual_mask;
		float max_residual[8];
		uint32_t viol_count[8];
		float dt_input_seconds;
		float dt_clamped_seconds;
		float dt_dropped_seconds;
		float dt_dropped_total_seconds;
		uint32_t active_chain_nodes;
		uint32_t active_sheet_particles;
		uint32_t active_colliders;
		uint32_t conflict_count;
		uint64_t reserved0[4];
	};
	static_assert(sizeof(FrameStatsRecord) == 192, "core frame stats layout");

	/** Whether the diagnostics take the statistics of the update just made. The core clears its per-call counters on every update,
	 *  also on one without a substep (no time passed, a pause, a frame shorter than the fixed step): those keep the last step's. */
	inline bool TakesFrameStats(const FrameStatsRecord& now, bool reset, bool haveStats)
	{
		return now.substeps_executed > 0u || reset || !haveStats;
	}

	/** One extension statistics record (16 B): X2 {active links, pulled pairs, max correction m (float), flags}; X5 {fired
	 *  policy, fade remaining, jump count, flags}; X9 {candidate pairs, hit pairs, max push m (float), flags}; X12 {static
	 *  hits, ground hits, max lift m (float), flags}. flags bit0 = a counter saturated. */
	struct ExtensionStatsRecord
	{
		uint32_t words[4];
		float AsFloat(int k) const
		{
			float f;
			std::memcpy(&f, &words[k], sizeof f);
			return f;
		}
	};
	static_assert(sizeof(ExtensionStatsRecord) == 16, "extension stats layout");

	/** An extension the library offers */
	struct ExtensionDescriptor
	{
		uint32_t id = 0;
		uint32_t version = 0;
		std::string key;
		uint32_t ruleVersion = 0;
		uint32_t defaultMode = MIYURA_RIG_EXT_MODE_OFF;
		bool implemented = false;
	};

	inline std::vector<ExtensionDescriptor> LibraryExtensions()
	{
		const FpGuard fp;
		std::vector<ExtensionDescriptor> out;
		const uint32_t n = miyura_rig_extension_count();
		for (uint32_t i = 0; i < n; ++i)
		{
			MiyuraRigExtensionInfo info;
			std::memset(&info, 0, sizeof info);
			info.struct_size = sizeof info;
			if (miyura_rig_get_extension_info(i, &info) != MIYURA_RIG_OK)
			{
				continue;
			}
			ExtensionDescriptor d;
			d.id = info.extension_id;
			d.version = info.version;
			size_t len = 0;
			while (len < sizeof info.key && info.key[len] != '\0')
			{
				++len;
			}
			d.key.assign(info.key, len);
			d.ruleVersion = info.rule_version;
			d.defaultMode = info.default_mode;
			d.implemented = info.implemented != 0u;
			out.push_back(d);
		}
		return out;
	}

	struct SessionSettings
	{
		uint32_t timePolicy = kTimeSubstepFixed;
		uint32_t maxSubsteps = 4;
		uint32_t warmupSteps = 0;
		float maxDtClamp = 0.1f;
		bool dropLateTime = false;  // real-time hosts: time beyond maxSubsteps is dropped, not owed
		float rootLinearInertiaScale = 1.0f;
		float rootAngularInertiaScale = 1.0f;
	};

	struct BuildInput
	{
		const SkeletonData* skeleton = nullptr;  // required
		const SkinData* skin = nullptr;
		std::string rulesJson;
		std::string presetsJson;
		// Asset mode: a non-empty assetText replaces analysis. miyura.asset/3 binds to the skeleton by bone name in the rig;
		// miyura.asset/2 carries its own skeleton and assetBones lists the document's bones in order.
		std::string assetText;
		std::vector<std::string> assetBones;
		double referenceOrigin[3] = {0.0, 0.0, 0.0};
		uint32_t boneAxis = MIYURA_RIG_AXIS_PLUS_X;
		bool stripNames = false;
		double worldUp[3] = {0.0, 0.0, 1.0};
		std::vector<std::string> manualAddRoots;
		std::vector<std::string> manualRemoveRoots;
		std::vector<ChainOverride> chainOverrides;
		uint32_t buildFlags = 0;  // build flag bits of the public header
		SessionSettings session;
		bool ground = false;
		double groundHeight = 0.0;  // host units (cm)
		double groundMargin = 1.2;  // host units (cm)
		// declarations (analysis mode). A name the skeleton or the discovered chains do not have is skipped and listed in
		// BuildReport::ignored, never an error.
		float nominalFrameDt = 0.0f;  // build-time frame interval of the frame-based extension fields; 0 keeps the rig default
		std::vector<ExtensionSetting> extensionModes;
		std::vector<ExtensionParam> extensionParams;
		std::vector<ColliderSpec> colliders;
		std::vector<ColliderOverrideSpec> colliderOverrides;
		std::vector<ChainFilterSpec> chainFilters;
		std::vector<ReferenceBoneSpec> referenceBones;
		std::vector<X2LinkSpec> x2Links;
	};

	/** Equal in everything but the presets text: a session built from a can take b by a presets hot update. */
	inline bool SameBuildExceptPresets(const BuildInput& a, const BuildInput& b)
	{
		auto eq = [](const auto& x, const auto& y) { return std::memcmp(&x, &y, sizeof x) == 0; };
		auto same = [](const auto& xs, const auto& ys, auto&& f) {
			if (xs.size() != ys.size())
			{
				return false;
			}
			for (size_t i = 0; i < xs.size(); ++i)
			{
				if (!f(xs[i], ys[i]))
				{
					return false;
				}
			}
			return true;
		};
		const SessionSettings& sa = a.session;
		const SessionSettings& sb = b.session;
		return a.rulesJson == b.rulesJson && a.assetText == b.assetText && a.assetBones == b.assetBones && eq(a.referenceOrigin, b.referenceOrigin) &&
		       a.boneAxis == b.boneAxis && a.stripNames == b.stripNames && eq(a.worldUp, b.worldUp) && a.manualAddRoots == b.manualAddRoots &&
		       a.manualRemoveRoots == b.manualRemoveRoots && a.buildFlags == b.buildFlags && a.ground == b.ground && a.groundHeight == b.groundHeight &&
		       a.groundMargin == b.groundMargin && a.nominalFrameDt == b.nominalFrameDt && sa.timePolicy == sb.timePolicy &&
		       sa.maxSubsteps == sb.maxSubsteps && sa.dropLateTime == sb.dropLateTime && sa.warmupSteps == sb.warmupSteps && sa.maxDtClamp == sb.maxDtClamp &&
		       sa.rootLinearInertiaScale == sb.rootLinearInertiaScale && sa.rootAngularInertiaScale == sb.rootAngularInertiaScale &&
		       same(a.chainOverrides, b.chainOverrides, [](const ChainOverride& x, const ChainOverride& y) {
			       return x.rootBone == y.rootBone && x.presetName == y.presetName && x.collision == y.collision;
		       }) &&
		       same(a.extensionModes, b.extensionModes, [](const ExtensionSetting& x, const ExtensionSetting& y) { return x.id == y.id && x.mode == y.mode; }) &&
		       same(a.extensionParams, b.extensionParams, [](const ExtensionParam& x, const ExtensionParam& y) {
			       return x.id == y.id && x.name == y.name && x.values == y.values;
		       }) &&
		       same(a.colliders, b.colliders, [&](const ColliderSpec& x, const ColliderSpec& y) {
			       return x.bone == y.bone && x.kind == y.kind && x.layerMask == y.layerMask && eq(x.local, y.local) && eq(x.p0, y.p0) &&
			              eq(x.p1, y.p1) && eq(x.radii, y.radii) && x.surfaceFriction == y.surfaceFriction && x.barrierWidth == y.barrierWidth &&
			              x.barrierStiffness == y.barrierStiffness && x.oneSidedMargin == y.oneSidedMargin;
		       }) &&
		       same(a.colliderOverrides, b.colliderOverrides, [](const ColliderOverrideSpec& x, const ColliderOverrideSpec& y) {
			       return x.boneA == y.boneA && x.boneB == y.boneB && x.zoneMask == y.zoneMask && x.flags == y.flags && x.radius == y.radius &&
			              x.margin == y.margin;
		       }) &&
		       same(a.chainFilters, b.chainFilters, [](const ChainFilterSpec& x, const ChainFilterSpec& y) {
			       return x.root == y.root && x.flags == y.flags && x.layerMask == y.layerMask && x.nodeExcludeMask == y.nodeExcludeMask;
		       }) &&
		       same(a.referenceBones, b.referenceBones, [](const ReferenceBoneSpec& x, const ReferenceBoneSpec& y) { return x.root == y.root && x.bone == y.bone; }) &&
		       same(a.x2Links, b.x2Links, [](const X2LinkSpec& x, const X2LinkSpec& y) {
			       return x.rootA == y.rootA && x.rootB == y.rootB && x.firstDepth == y.firstDepth && x.pairCount == y.pairCount &&
			              x.stiffness == y.stiffness && x.maxStretchRatio == y.maxStretchRatio;
		       });
	}

	struct ChainSummary
	{
		std::string root;
		uint32_t boneCount = 0;
		uint32_t nodeCount = 0;
		uint32_t solverKind = 0;
		uint32_t skipReason = 0;
		int32_t presetIndex = -1;
		int32_t sheetIndex = -1;
		int32_t sheetColumn = -1;
	};

	struct BuildReport
	{
		bool assetMode = false;
		uint32_t assetSchema = 0;      // schema version of the loaded document (2 or 3), 0 in analysis mode
		uint32_t assetForm = 0;        // v3: 0 compact (rebuilt, editable), 1 full (stored model)
		uint32_t assetFlags = 0;       // asset information flags of the rig header
		uint32_t restWarnCount = 0;
		float restMaxDevM = 0.0f;
		uint32_t profileVersion = 0;   // session identity (core)
		uint32_t runMode = 0;
		std::vector<std::string> extensions;  // enabled extension keys, ascending id
		std::string digests[3];        // T / C / P, 64 hex digits each
		uint32_t chains = 0;
		uint32_t sheets = 0;
		uint32_t skippedChains = 0;
		uint32_t outputBones = 0;
		uint32_t chainNodes = 0;
		uint32_t sheetNodes = 0;
		uint32_t colliders = 0;
		uint32_t pushoutRows = 0;
		std::vector<ChainSummary> chainList;
		std::vector<std::string> ignored;  // declarations whose bone or chain was not found
	};

	/** One output bone driven by a cloth sheet: the host bone plus its position inside the sheet. */
	struct ClothBone
	{
		int32_t hostBone = -1;
		uint32_t sheetIndex = 0;
		uint32_t nodeIndex = 0;  // row * column_count + column
	};

	inline std::vector<std::string> ReportLines(const BuildReport& r)
	{
		std::vector<std::string> out;
		char line[256];
		std::snprintf(line, sizeof line, "mode=%s chains=%u sheets=%u skipped=%u chain_nodes=%u sheet_nodes=%u output_bones=%u colliders=%u pushout_rows=%u",
		              r.assetMode ? "asset" : "analysis", r.chains, r.sheets, r.skippedChains, r.chainNodes, r.sheetNodes, r.outputBones,
		              r.colliders, r.pushoutRows);
		out.emplace_back(line);
		std::string ext;
		for (const std::string& e : r.extensions)
		{
			ext += (ext.empty() ? "" : "+") + e;
		}
		std::snprintf(line, sizeof line, "identity profile=%u run_mode=%u extensions=%s T=%.16s C=%.16s P=%.16s", r.profileVersion, r.runMode,
		              ext.empty() ? "none" : ext.c_str(), r.digests[0].c_str(), r.digests[1].c_str(), r.digests[2].c_str());
		out.emplace_back(line);
		if (r.assetSchema != 0u)
		{
			std::snprintf(line, sizeof line, "asset schema=%u form=%s rest_warn=%u rest_max_dev_m=%.3g library_changed=%d", r.assetSchema,
			              r.assetSchema == 3u ? (r.assetForm ? "full" : "compact") : "v2", r.restWarnCount, static_cast<double>(r.restMaxDevM),
			              (r.assetFlags & MIYURA_RIG_ASSET_INFO_LIBRARY_CHANGED) ? 1 : 0);
			out.emplace_back(line);
		}
		for (const ChainSummary& c : r.chainList)
		{
			std::snprintf(line, sizeof line, "chain root=%s bones=%u nodes=%u solver=%u preset=%d sheet=%d column=%d skip=%u", c.root.c_str(),
			              c.boneCount, c.nodeCount, c.solverKind, c.presetIndex, c.sheetIndex, c.sheetColumn, c.skipReason);
			out.emplace_back(line);
		}
		for (const std::string& g : r.ignored)
		{
			out.emplace_back("ignored " + g);
		}
		return out;
	}

	struct FrameParams
	{
		int64_t frameIndex = 0;
		double simTimeSeconds = 0.0;
		float dtSeconds = 1.0f / 60.0f;
		bool reset = false;
		bool pause = false;
		uint32_t warmupOverride = 0;           // with reset: > 0 replaces the session warm-up count
		float linearInertiaOverride = -1.0f;   // [0, 1] overrides this frame; < 0 = off
		float wind[3] = {0.0f, 0.0f, 0.0f};    // host axes, metres per second
		float gustAmplitude = 0.0f;
		float gustFrequencyHz = 0.6f;
		bool diagResiduals = false;            // the core fills the residual statistics of this step (diagnostics cost)
	};

	/** The node's warm-up switch: one request per rising edge. A request that falls on a reset frame waits for the next frame
	 *  that is not one (a reset frame shows the reset pose, and its step would throw the warm-up away). */
	struct WarmupRequest
	{
		bool latch = false;
		bool pending = false;

		/** Called once a frame; true when the warm-up is due now */
		bool Take(bool on, bool resetFrame)
		{
			pending = pending || (on && !latch);
			latch = on;
			if (!pending || resetFrame)
			{
				return false;
			}
			pending = false;
			return true;
		}
	};

	/** Write-back plan: every output bone plus the (non-output) descendants whose component transform follows it. */
	struct SlotOp
	{
		int32_t bone = -1;
		int32_t slot = -1;        // row of the output quaternion table, -1 for followers
		int32_t parentBone = -1;
		int32_t parentOp = -1;    // index into ops, -1 when the parent is not rewritten
	};

	struct SlotPlan
	{
		bool ok = true;
		std::vector<SlotOp> ops;  // ascending bone index (parent first)
	};

	inline SlotPlan BuildSlotPlan(const std::vector<int32_t>& outputHostBones, const std::vector<int32_t>& parents)
	{
		SlotPlan plan;
		const size_t n = parents.size();
		std::vector<int32_t> slotOf(n, -1);
		std::vector<uint8_t> touched(n, 0u);
		for (size_t s = 0; s < outputHostBones.size(); ++s)
		{
			const int32_t b = outputHostBones[s];
			if (b < 0 || static_cast<size_t>(b) >= n)
			{
				plan.ok = false;
				return plan;
			}
			slotOf[static_cast<size_t>(b)] = static_cast<int32_t>(s);
			touched[static_cast<size_t>(b)] = 1u;
		}
		std::vector<int32_t> opOf(n, -1);
		for (size_t i = 0; i < n; ++i)
		{
			const int32_t p = parents[i];
			if (p >= static_cast<int32_t>(i))
			{
				plan.ok = false;  // bones must be parent-first
				return plan;
			}
			if (p >= 0 && touched[static_cast<size_t>(p)])
			{
				touched[i] = 1u;
			}
			if (!touched[i])
			{
				continue;
			}
			SlotOp op;
			op.bone = static_cast<int32_t>(i);
			op.slot = slotOf[i];
			op.parentBone = p;
			op.parentOp = p >= 0 ? opOf[static_cast<size_t>(p)] : -1;
			opOf[i] = static_cast<int32_t>(plan.ops.size());
			plan.ops.push_back(op);
		}
		return plan;
	}

	/** Everything a session takes from the reference skeleton is the same, bit for bit. */
	inline bool SameSkeleton(const SkeletonData& a, const SkeletonData& b)
	{
		auto bits = [](const std::vector<double>& x, const std::vector<double>& y) {
			return x.size() == y.size() && (x.empty() || std::memcmp(x.data(), y.data(), x.size() * sizeof(double)) == 0);
		};
		return a.names == b.names && a.parents == b.parents && a.flags == b.flags && bits(a.restMatrices, b.restMatrices) &&
		       bits(a.heads, b.heads) && bits(a.tails, b.tails);
	}

	/** Whether a session survives a change of the required bones (LOD switch): a running session, the same asset object and
	 *  an unchanged reference skeleton. Edits of the asset are not judged here: the host applies them as on any frame
	 *  (presets hot update, otherwise a rebuild). */
	inline bool CanKeepSession(bool sessionValid, const SkeletonData& built, const SkeletonData& now, const void* builtAsset, const void* asset)
	{
		return sessionValid && asset != nullptr && asset == builtAsset && SameSkeleton(built, now);
	}

	/** out = a, then b (FMatrix convention: row vectors, translation in elements 12 to 14). out must not alias a or b. */
	inline void Multiply(const double a[16], const double b[16], double out[16])
	{
		for (int r = 0; r < 4; ++r)
		{
			for (int c = 0; c < 4; ++c)
			{
				out[r * 4 + c] = a[r * 4] * b[c] + a[r * 4 + 1] * b[4 + c] + a[r * 4 + 2] * b[8 + c] + a[r * 4 + 3] * b[12 + c];
			}
		}
	}

	/** Inverse of an affine transform (FMatrix layout); false when its 3x3 part is singular. */
	inline bool InvertAffine(const double m[16], double out[16])
	{
		const double c0 = m[5] * m[10] - m[6] * m[9], c1 = m[6] * m[8] - m[4] * m[10], c2 = m[4] * m[9] - m[5] * m[8];
		const double det = m[0] * c0 + m[1] * c1 + m[2] * c2;
		if (det == 0.0)
		{
			return false;
		}
		const double i = 1.0 / det;
		out[0] = c0 * i;
		out[4] = c1 * i;
		out[8] = c2 * i;
		out[1] = (m[2] * m[9] - m[1] * m[10]) * i;
		out[5] = (m[0] * m[10] - m[2] * m[8]) * i;
		out[9] = (m[1] * m[8] - m[0] * m[9]) * i;
		out[2] = (m[1] * m[6] - m[2] * m[5]) * i;
		out[6] = (m[2] * m[4] - m[0] * m[6]) * i;
		out[10] = (m[0] * m[5] - m[1] * m[4]) * i;
		out[3] = out[7] = out[11] = 0.0;
		for (int c = 0; c < 3; ++c)
		{
			out[12 + c] = -(m[12] * out[c] + m[13] * out[4 + c] + m[14] * out[8 + c]);
		}
		out[15] = 1.0;
		return true;
	}

	/** A rig input row whose bone the current LOD does not have: component matrix = relative, then the ancestor's. */
	struct MissingSample
	{
		int32_t row = -1;
		int32_t ancestor = -1;  // nearest host bone above it that the LOD has
		double relative[16] = {};
	};

	/** Missing bones follow their nearest present ancestor as in the reference pose, instead of keeping the last matrix they
	 *  were sampled with (a collider would stay where the character was at the LOD switch). present: one per host bone. */
	inline std::vector<MissingSample> PlanMissingSamples(const std::vector<int32_t>& sampleMap, const SkeletonData& sk,
	                                                     const std::vector<uint8_t>& present)
	{
		std::vector<MissingSample> out;
		const size_t n = sk.Count();
		for (size_t row = 0; row < sampleMap.size(); ++row)
		{
			const int32_t bone = sampleMap[row];
			if (bone < 0 || static_cast<size_t>(bone) >= n || static_cast<size_t>(bone) >= present.size() || present[static_cast<size_t>(bone)])
			{
				continue;
			}
			int32_t a = sk.parents[static_cast<size_t>(bone)];
			while (a >= 0 && !present[static_cast<size_t>(a)])
			{
				a = sk.parents[static_cast<size_t>(a)];
			}
			double inverse[16];
			if (a < 0 || !InvertAffine(&sk.restMatrices[static_cast<size_t>(a) * 16u], inverse))
			{
				continue;
			}
			MissingSample m;
			m.row = static_cast<int32_t>(row);
			m.ancestor = a;
			Multiply(&sk.restMatrices[static_cast<size_t>(bone) * 16u], inverse, m.relative);
			out.push_back(m);
		}
		return out;
	}

	/** Whether a write-back entry takes the reference pose's local translation instead of the animation's (node option, for
	 *  motions with baked physics): only bones the solver drives, and never a root bone, whose translation is the motion. */
	inline bool TakesReferenceTranslation(bool option, int32_t slot, int32_t parentBone)
	{
		return option && slot >= 0 && parentBone >= 0;
	}

	/** Animation to reference translation by the node's blend weight; exactly the reference at 1. */
	inline void BlendTranslation(const double animation[3], const double reference[3], double weight, double out[3])
	{
		for (int k = 0; k < 3; ++k)
		{
			out[k] = weight >= 1.0 ? reference[k] : animation[k] + (reference[k] - animation[k]) * weight;
		}
	}

	/**
	 * Local translation of a cloth sheet's bone from its solved position. A sheet's bones leave their rest distances, so rotations
	 * alone do not show the cloth as it was solved. The rig gives the position in the world's lengths along the parent's axes; the
	 * pose wants it in the parent's own units. False, and the animation's translation stays: a chain's bone or a follower, a root
	 * bone, a parent whose scale is not uniform, or a scaled component (the rig builds from the skeleton, which does not know it).
	 */
	inline bool SolvedTranslation(bool sheetBone, int32_t parentBone, const float solved[3], const double componentScale[3],
	                              const double parentScale[3], double out[3])
	{
		if (!sheetBone || parentBone < 0)
		{
			return false;
		}
		const double s = parentScale[0];
		for (int k = 0; k < 3; ++k)
		{
			if (!(componentScale[k] > 0.99 && componentScale[k] < 1.01) || !(s > 0.0) || !(parentScale[k] > 0.99 * s && parentScale[k] < 1.01 * s))
			{
				return false;
			}
		}
		for (int k = 0; k < 3; ++k)
		{
			out[k] = static_cast<double>(solved[k]) / parentScale[k];
		}
		return true;
	}

	/** Rig context + session with every per-frame buffer allocated at build time. One instance per animation instance. */
	class RigRuntime
	{
	public:
		RigRuntime() = default;
		RigRuntime(const RigRuntime&) = delete;
		RigRuntime& operator=(const RigRuntime&) = delete;
		~RigRuntime() { Reset(); }

		void Reset()
		{
			if (sess_)
			{
				miyura_rig_session_destroy(sess_);
				sess_ = nullptr;
			}
			if (ctx_)
			{
				miyura_rig_destroy(ctx_);
				ctx_ = nullptr;
			}
			inMatrices_.clear();
			outQuats_.clear();
			outPositions_.clear();
			sampleMap_.clear();
			outputBones_.clear();
			std::memset(arm_, 0, sizeof arm_);
		}

		bool Valid() const { return sess_ != nullptr; }
		const MiyuraRigSessionInfo& Info() const { return info_; }
		const BuildReport& Report() const { return report_; }

		/** Component-space bone matrices, rig skeleton order, FMatrix layout (16 doubles per bone). Preloaded with the rest pose. */
		double* InMatrices() { return inMatrices_.data(); }
		/** Component-to-world matrix (16 doubles, FMatrix layout). */
		double* ArmWorld() { return arm_; }
		/** Local rotations of the output bones, xyzw, one row per output bone. */
		const float* OutQuats() const { return outQuats_.data(); }
		/** Local positions of the output bones, host units, along the parent's axes, one row per output bone. */
		const float* OutPositions() const { return outPositions_.data(); }
		/** Whether output row `slot` drives a bone of a cloth sheet. */
		bool IsSheetRow(int32_t slot) const
		{
			return slot >= 0 && static_cast<size_t>(slot) < outputBones_.size() && outputBones_[static_cast<size_t>(slot)].body_kind == kBodyKindSheet;
		}
		/** Rig skeleton index -> host skeleton index (identity in analysis mode, the asset bone mapping in asset mode). */
		const std::vector<int32_t>& SampleMap() const { return sampleMap_; }
		const std::vector<MiyuraRigOutputBone>& OutputBones() const { return outputBones_; }

		/** Output bones as host skeleton indices, in output row order. */
		std::vector<int32_t> OutputHostBones() const
		{
			std::vector<int32_t> out;
			out.reserve(outputBones_.size());
			for (const MiyuraRigOutputBone& o : outputBones_)
			{
				out.push_back(sampleMap_[o.bone]);
			}
			return out;
		}

		/** Output bones that belong to a cloth sheet (the cloth bone mapping). */
		std::vector<ClothBone> ClothBones() const
		{
			std::vector<ClothBone> out;
			for (const MiyuraRigOutputBone& o : outputBones_)
			{
				if (o.body_kind == kBodyKindSheet)
				{
					out.push_back(ClothBone{sampleMap_[o.bone], o.body_index, o.node_index});
				}
			}
			return out;
		}

		Failure Build(const BuildInput& in, BuildReport* reportOut = nullptr)
		{
			const FpGuard fp;
			Reset();
			report_ = BuildReport();
			const Failure f = BuildImpl(in);
			if (!f.Ok())
			{
				Reset();
				return f;
			}
			if (reportOut)
			{
				*reportOut = report_;
			}
			return Failure();
		}

		/** The built model as a `.miyura` (miyura.asset/3). flags: the rig's asset export flags (0 = compact form, decimal). */
		Failure ExportAsset(std::string& out, uint32_t flags = 0u) const
		{
			const FpGuard fp;
			out.clear();
			if (!ctx_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "nothing built");
			}
			MiyuraRigAssetExportOptions o;
			o.struct_size = sizeof o;
			o.flags = flags;
			MiyuraRigError err = NewError();
			size_t n = 0;
			MiyuraRigStatus st = miyura_rig_export_asset(ctx_, &o, nullptr, 0, &n, &err);
			if (st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
			{
				return MakeFailure(st == MIYURA_RIG_OK ? MIYURA_RIG_ERR_INTERNAL : st, err, "export_asset");
			}
			std::string buf(n + 1u, '\0');
			if ((st = miyura_rig_export_asset(ctx_, &o, &buf[0], buf.size(), &n, &err)) != MIYURA_RIG_OK)
			{
				return MakeFailure(st, err, "export_asset");
			}
			buf.resize(n);
			out.swap(buf);
			return Failure();
		}

		/** A 0.1.1 asset (miyura.asset/1) rebuilt as a compact miyura.asset/3 on in.skeleton with the Unreal convention. Needs
		 *  the asset's editor binding; the report says what was converted, approximated or dropped. Leaves this runtime empty. */
		Migration MigrateAsset(const BuildInput& in, const std::string& v1)
		{
			const FpGuard fp;
			Reset();
			Migration m;
			if (!in.skeleton || in.skeleton->Count() == 0)
			{
				m.failure = Custom(MIYURA_RIG_CODE_BAD_SKELETON, "no skeleton");
				return m;
			}
			MiyuraRigError err = NewError();
			MiyuraRigStatus st = miyura_rig_create(&ctx_);
			if (st == MIYURA_RIG_OK)
			{
				m.failure = LoadSkeleton(in, *in.skeleton);
			}
			if (st != MIYURA_RIG_OK || !m.failure.Ok())
			{
				if (m.failure.Ok())
				{
					m.failure = MakeFailure(st, err, "create");
				}
				Reset();
				return m;
			}
			size_t n = 0, r = 0;
			st = miyura_rig_migrate_asset(ctx_, v1.data(), v1.size(), 0u, nullptr, 0, &n, nullptr, 0, &r, &err);
			if (st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
			{
				const MiyuraRigError first = err;
				std::string rep(r + 1u, '\0');
				size_t n2 = 0;
				err = NewError();
				miyura_rig_migrate_asset(ctx_, v1.data(), v1.size(), 0u, nullptr, 0, &n2, &rep[0], rep.size(), &r, &err);
				rep.resize(r);
				m.report = rep;
				m.failure = MakeFailure(st, first, "migrate_asset");
				Reset();
				return m;
			}
			std::string out(n + 1u, '\0'), rep(r + 1u, '\0');
			err = NewError();
			st = miyura_rig_migrate_asset(ctx_, v1.data(), v1.size(), 0u, &out[0], out.size(), &n, &rep[0], rep.size(), &r, &err);
			Reset();
			if (st != MIYURA_RIG_OK)
			{
				m.failure = MakeFailure(st, err, "migrate_asset");
				return m;
			}
			out.resize(n);
			rep.resize(r);
			m.text.swap(out);
			m.report.swap(rep);
			return m;
		}

		/** Presets changed and nothing else: reload them (the rig rebuilds the model with the same settings) and hot-update the
		 *  session. WRONG_STATE when a topology / config field or the extension set changed: rebuild the session instead. */
		Failure UpdatePresets(const std::string& presetsJson)
		{
			const FpGuard fp;
			if (!ctx_ || !sess_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "no session");
			}
			MiyuraRigError err = NewError();
			MiyuraRigStatus st = miyura_rig_load_presets(ctx_, presetsJson.data(), presetsJson.size(), &err);
			if (st != MIYURA_RIG_OK)
			{
				return MakeFailure(st, err, "load_presets");
			}
			if ((st = miyura_rig_session_update_params(sess_, ctx_, &err)) != MIYURA_RIG_OK)
			{
				return MakeFailure(st, err, "update_params");
			}
			return Failure();
		}

		/** Immediate warm-up from the pose in InMatrices / ArmWorld: steps without output or frame advance. No heap allocation. */
		Failure Warmup(uint32_t steps)
		{
			const FpGuard fp;
			if (!sess_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "no session");
			}
			MiyuraRigError err = NewError();
			const MiyuraRigStatus st = miyura_rig_session_warmup(sess_, inMatrices_.data(), arm_, steps, &err);
			return st == MIYURA_RIG_OK ? Failure() : MakeFailure(st, err, "warmup");
		}

		/** Session state snapshot (core format). A restored session continues bit-exactly. */
		// TODO: not with every extension off and a moving skirt in contact: that session writes the frozen v2 format, which
		// has no room for the sheet contacts (contact_area_bytes in the core), and continues about 1e-7 m off.
		Failure SaveState(std::vector<uint8_t>& out) const
		{
			const FpGuard fp;
			out.clear();
			if (!sess_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "no session");
			}
			size_t n = 0;
			MiyuraRigStatus st = miyura_rig_session_snapshot_size(sess_, &n);
			if (st != MIYURA_RIG_OK)
			{
				return MakeFailure(st, NewError(), "snapshot_size");
			}
			out.resize(n);
			size_t written = 0;
			if ((st = miyura_rig_session_snapshot_save(sess_, out.data(), out.size(), &written)) != MIYURA_RIG_OK)
			{
				out.clear();
				return MakeFailure(st, NewError(), "snapshot_save");
			}
			out.resize(written);
			return Failure();
		}

		Failure LoadState(const std::vector<uint8_t>& in)
		{
			const FpGuard fp;
			if (!sess_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "no session");
			}
			const MiyuraRigStatus st = miyura_rig_session_snapshot_load(sess_, in.data(), in.size());
			return st == MIYURA_RIG_OK ? Failure() : MakeFailure(st, NewError(), "snapshot_load");
		}

		/** Build report (miyura.report/1 JSON) of the sections asked for; empty when nothing is built */
		std::string BuildReportJson(uint32_t sections = MIYURA_RIG_REPORT_ALL) const
		{
			const FpGuard fp;
			if (!ctx_)
			{
				return std::string();
			}
			size_t n = 0;
			if (miyura_rig_get_build_report(ctx_, sections, nullptr, 0, &n) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
			{
				return std::string();
			}
			std::string out(n + 1u, '\0');
			if (miyura_rig_get_build_report(ctx_, sections, &out[0], out.size(), &n) != MIYURA_RIG_OK)
			{
				return std::string();
			}
			out.resize(n);
			return out;
		}

		/** Build result of every discovered chain (requested / effective preset and solver, retreat reason, group, sources) */
		std::vector<MiyuraRigChainBuildInfo> ChainBuildInfos() const
		{
			const FpGuard fp;
			std::vector<MiyuraRigChainBuildInfo> out;
			uint32_t count = 0;
			if (!ctx_ || miyura_rig_get_chain_count(ctx_, &count) != MIYURA_RIG_OK)
			{
				return out;
			}
			for (uint32_t c = 0; c < count; ++c)
			{
				MiyuraRigChainBuildInfo bi;
				std::memset(&bi, 0, sizeof bi);
				bi.struct_size = sizeof bi;
				if (miyura_rig_get_chain_build_info(ctx_, c, &bi) == MIYURA_RIG_OK)
				{
					out.push_back(bi);
				}
			}
			return out;
		}

		/** Effective colliders of the built model (host space and units) */
		std::vector<MiyuraRigDiagCollider> DiagColliders() const
		{
			const FpGuard fp;
			std::vector<MiyuraRigDiagCollider> out;
			uint32_t n = 0;
			if (!ctx_ || miyura_rig_get_diag_colliders(ctx_, nullptr, 0, &n) != MIYURA_RIG_OK || n == 0)
			{
				return out;
			}
			out.resize(n);
			for (MiyuraRigDiagCollider& c : out)
			{
				std::memset(&c, 0, sizeof c);
				c.struct_size = sizeof c;
			}
			if (miyura_rig_get_diag_colliders(ctx_, out.data(), n, &n) != MIYURA_RIG_OK)
			{
				out.clear();
			}
			return out;
		}

		/** Collider overrides the context holds (read back after the build) */
		std::vector<MiyuraRigColliderOverride> ColliderOverrides() const
		{
			const FpGuard fp;
			std::vector<MiyuraRigColliderOverride> out;
			uint32_t n = 0;
			if (!ctx_ || miyura_rig_get_collider_overrides(ctx_, nullptr, 0, &n) != MIYURA_RIG_OK || n == 0)
			{
				return out;
			}
			out.resize(n);
			for (MiyuraRigColliderOverride& o : out)
			{
				std::memset(&o, 0, sizeof o);
				o.struct_size = sizeof o;
			}
			if (miyura_rig_get_collider_overrides(ctx_, out.data(), n, &n) != MIYURA_RIG_OK)
			{
				out.clear();
			}
			return out;
		}

		/** X2 links in effect after the build, with their source (declared / automatic / joint) */
		std::vector<MiyuraRigX2EffectiveLink> X2EffectiveLinks() const
		{
			std::vector<MiyuraRigX2EffectiveLink> out;
			size_t n = 0;
			if (!ctx_ || miyura_rig_get_x2_effective_links(ctx_, nullptr, 0, &n) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL || n == 0)
			{
				return out;
			}
			out.resize(n);
			if (miyura_rig_get_x2_effective_links(ctx_, out.data(), out.size(), &n) != MIYURA_RIG_OK)
			{
				out.clear();
			}
			return out;
		}

		/** X2 link suggestions for the discovered chains (same-anchor sibling groups in ring order) */
		std::vector<MiyuraRigX2Link> SuggestedX2Links(bool closeLoop = true) const
		{
			std::vector<MiyuraRigX2Link> out;
			if (!ctx_)
			{
				return out;
			}
			MiyuraRigX2SuggestOptions o;
			std::memset(&o, 0, sizeof o);
			o.struct_size = sizeof o;
			o.flags = closeLoop ? MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP : 0u;
			o.stiffness = 1.0f;
			o.max_stretch_ratio = 1.1f;
			size_t n = 0;
			if (miyura_rig_suggest_x2_links(ctx_, &o, nullptr, 0, &n) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL || n == 0)
			{
				return out;
			}
			out.resize(n);
			if (miyura_rig_suggest_x2_links(ctx_, &o, out.data(), out.size(), &n) != MIYURA_RIG_OK)
			{
				out.clear();
			}
			return out;
		}

		/** Suggested X5 reference bone per discovered chain, as host bone indices (-1 = none) */
		std::vector<int32_t> SuggestedReferenceBones() const
		{
			std::vector<int32_t> out;
			size_t n = 0;
			if (!ctx_ || miyura_rig_suggest_chain_reference_bones(ctx_, nullptr, 0, &n) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL || n == 0)
			{
				return out;
			}
			out.resize(n);
			if (miyura_rig_suggest_chain_reference_bones(ctx_, out.data(), out.size(), &n) != MIYURA_RIG_OK)
			{
				out.clear();
				return out;
			}
			for (int32_t& b : out)
			{
				b = (b >= 0 && static_cast<size_t>(b) < sampleMap_.size()) ? sampleMap_[static_cast<size_t>(b)] : -1;
			}
			return out;
		}

		/** Name of a preset of the context's library, empty when out of range */
		std::string PresetName(int32_t index) const
		{
			const FpGuard fp;
			if (!ctx_ || index < 0)
			{
				return std::string();
			}
			size_t n = 0;
			const MiyuraRigStatus q = miyura_rig_get_preset_name(ctx_, static_cast<uint32_t>(index), nullptr, 0, &n);
			if ((q != MIYURA_RIG_OK && q != MIYURA_RIG_ERR_BUFFER_TOO_SMALL) || n == 0)
			{
				return std::string();
			}
			std::string out(n + 1u, '\0');
			if (miyura_rig_get_preset_name(ctx_, static_cast<uint32_t>(index), &out[0], out.size(), &n) != MIYURA_RIG_OK)
			{
				return std::string();
			}
			out.resize(n);
			return out;
		}

		/** Per-chain build status (A3): requested and effective preset / solver, retreat reason, group and column, collider
		 *  sources, effective zone mask, X5 reference bone, extensions the chain is non-neutral in */
		std::vector<std::string> ChainStatusLines() const
		{
			const FpGuard fp;
			static const char* const kSolver[] = {"hair", "ribbon", "pendant", "closed_ring", "open_sheet"};
			static const char* const kRetreat[] = {"none", "row_mismatch", "too_few_columns", "flare", "limb_cut_single", "sheet_limit",
			                                       "sheets_disabled", "user"};
			static const char* const kSource[] = {"skin_fit", "bone_fit", "host", "pmx", "vrm", "world", "asset"};
			auto solver = [&](int32_t preset, uint32_t s) { return preset < 0 ? "-" : (s < 5u ? kSolver[s] : "?"); };
			std::vector<std::string> out;
			for (const MiyuraRigChainBuildInfo& b : ChainBuildInfos())
			{
				std::string src;
				for (uint32_t k = 0; k < 7; ++k)
				{
					if (b.collider_sources & (1u << k))
					{
						src += (src.empty() ? "" : "+") + std::string(kSource[k]);
					}
				}
				const int32_t ref = b.x5_reference_bone >= 0 && static_cast<size_t>(b.x5_reference_bone) < sampleMap_.size()
				                        ? sampleMap_[static_cast<size_t>(b.x5_reference_bone)]
				                        : -1;
				const std::string refName = ref >= 0 && static_cast<size_t>(ref) < boneNames_.size() ? boneNames_[static_cast<size_t>(ref)] : "-";
				std::string req = PresetName(b.requested_preset), eff = PresetName(b.effective_preset);
				char line[512];
				std::snprintf(line, sizeof line,
				              "status root=%s requested=%s/%s effective=%s/%s retreat=%s group=%d column=%d%s%s%s sheet=%d sources=%s zones=0x%x "
				              "x5_reference=%s extensions=0x%x",
				              ChainRoot(b.chain).c_str(), req.empty() ? "-" : req.c_str(), solver(b.requested_preset, b.requested_solver),
				              eff.empty() ? "-" : eff.c_str(), solver(b.effective_preset, b.effective_solver),
				              b.retreat_reason < 8u ? kRetreat[b.retreat_reason] : "?", b.group_id, b.group_column,
				              (b.group_flags & MIYURA_RIG_GROUP_FLAG_CLOSED) ? " closed" : "", (b.group_flags & MIYURA_RIG_GROUP_FLAG_CUT_AFTER) ? " cut" : "",
				              (b.group_flags & MIYURA_RIG_GROUP_FLAG_SLIT_AFTER) ? " slit" : "", b.sheet_index, src.empty() ? "none" : src.c_str(),
				              b.effective_layer_mask, refName.c_str(), b.extension_mask);
				out.emplace_back(line);
			}
			return out;
		}

		/** Root bone name of a discovered chain (host skeleton), empty when unknown */
		const std::string& ChainRoot(uint32_t chain) const
		{
			static const std::string none;
			return chain < report_.chainList.size() ? report_.chainList[chain].root : none;
		}

		/** Core frame statistics of the last step (body_kind / body as the core: -1 = the instance). No heap allocation. */
		bool ReadFrameStats(uint32_t bodyKind, int32_t body, FrameStatsRecord& out) const
		{
			const FpGuard fp;
			if (!sess_)
			{
				return false;
			}
			std::memset(&out, 0, sizeof out);
			out.struct_size = sizeof out;
			MiyuraRigError err = NewError();
			return miyura_rig_session_read_core_stats(sess_, bodyKind, body, &out, sizeof out, &err) == MIYURA_RIG_OK;
		}

		/** Extension statistics of the last step (object: discovered chain, -1 = the instance). No heap allocation. */
		bool ReadExtensionStats(uint32_t id, int32_t object, ExtensionStatsRecord& out) const
		{
			const FpGuard fp;
			std::memset(&out, 0, sizeof out);
			return sess_ && miyura_rig_session_read_extension_stats(sess_, id, object, &out, sizeof out) == MIYURA_RIG_OK;
		}

		/** Node positions of a core chain after the last step (host frame, host units), xyz per node; returns the node count
		 *  written (0 when the chain is not a core chain or cap is too small). No heap allocation. */
		uint32_t ChainNodes(uint32_t chain, float* xyz, uint32_t capNodes) const
		{
			uint32_t n = 0;
			if (!sess_ || miyura_rig_session_get_chain_nodes(sess_, chain, xyz, capNodes, &n) != MIYURA_RIG_OK)
			{
				return 0u;
			}
			return n;
		}

		Failure SetGround(bool on, double heightHost, double marginHost)
		{
			const FpGuard fp;
			if (!sess_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "no session");
			}
			MiyuraRigError err = NewError();
			if (!on)
			{
				const MiyuraRigStatus st = miyura_rig_session_set_ground(sess_, nullptr, &err);
				return st == MIYURA_RIG_OK ? Failure() : MakeFailure(st, err, "set_ground");
			}
			MiyuraRigGround g;
			std::memset(&g, 0, sizeof g);
			g.struct_size = sizeof g;
			g.flags = MIYURA_RIG_GROUND_FLAG_ENABLED | MIYURA_RIG_GROUND_FLAG_TANGENT_FRICTION;
			g.point[2] = heightHost;
			g.normal[2] = 1.0;
			g.margin = marginHost;
			g.restitution = 0.0f;
			g.static_friction = 0.6f;
			g.dynamic_friction = 0.4f;
			g.stiffness_scale = 1.0f;
			const MiyuraRigStatus st = miyura_rig_session_set_ground(sess_, &g, &err);
			return st == MIYURA_RIG_OK ? Failure() : MakeFailure(st, err, "set_ground");
		}

		/** One online frame. No heap allocation on success. On failure nothing is written to the output rows. */
		Failure Step(const FrameParams& p)
		{
			const FpGuard fp;
			if (!sess_)
			{
				return Custom(MIYURA_RIG_CODE_WRONG_STATE, "no session");
			}
			MiyuraRigStepOptions o;
			miyura_rig_step_options_default(&o);
			o.dt_seconds = p.dtSeconds;
			o.sim_time_seconds = p.simTimeSeconds;
			o.frame_index = p.frameIndex < 0 ? 0u : static_cast<uint64_t>(p.frameIndex);
			if (p.reset)
			{
				o.flags |= MIYURA_RIG_STEP_FLAG_RESET_STATE;
				o.warmup_steps_override = p.warmupOverride;
			}
			if (p.pause)
			{
				o.flags |= MIYURA_RIG_STEP_FLAG_PAUSE;
			}
			if (p.diagResiduals)
			{
				o.flags |= MIYURA_RIG_STEP_FLAG_DIAG_RESIDUALS;
			}
			if (p.linearInertiaOverride >= 0.0f)
			{
				o.flags |= MIYURA_RIG_STEP_FLAG_OVERRIDE_LINEAR_INERTIA;
				o.override_linear_inertia_scale = p.linearInertiaOverride > 1.0f ? 1.0f : p.linearInertiaOverride;
			}
			const bool gust = p.gustAmplitude > 0.0f;
			if (gust || p.wind[0] != 0.0f || p.wind[1] != 0.0f || p.wind[2] != 0.0f)
			{
				o.wind_flags = MIYURA_RIG_WIND_FLAG_ENABLED | (gust ? MIYURA_RIG_WIND_FLAG_GUST : 0u);
				for (int k = 0; k < 3; ++k)
				{
					o.wind_velocity_mps[k] = p.wind[k];
				}
				o.gust_amplitude_mps = p.gustAmplitude;
				o.gust_freq_hz = p.gustFrequencyHz;
			}
			MiyuraRigError err = NewError();
			const MiyuraRigStatus st =
				miyura_rig_session_step_online(sess_, inMatrices_.data(), arm_, &o, outQuats_.data(), outPositions_.data(), &err);
			if (st != MIYURA_RIG_OK)
			{
				return MakeFailure(st, err, "step");
			}
			return Failure();
		}

	private:
		static Failure Fail(MiyuraRigStatus st, const MiyuraRigError& e, const char* stage) { return MakeFailure(st, e, stage); }

		Failure BuildImpl(const BuildInput& in)
		{
			if (!in.skeleton || in.skeleton->Count() == 0)
			{
				return Custom(MIYURA_RIG_CODE_BAD_SKELETON, "no skeleton");
			}
			const SkeletonData& sk = *in.skeleton;
			const size_t hostCount = sk.Count();
			if (sk.parents.size() != hostCount || sk.restMatrices.size() != hostCount * 16u || sk.heads.size() != hostCount * 3u ||
			    sk.tails.size() != hostCount * 3u || sk.flags.size() != hostCount)
			{
				return Custom(MIYURA_RIG_CODE_BAD_SKELETON, "skeleton arrays are inconsistent");
			}
			MiyuraRigVersionInfo ver;
			std::memset(&ver, 0, sizeof ver);
			ver.struct_size = sizeof ver;
			if (miyura_rig_query_version(&ver) != MIYURA_RIG_OK || ver.abi_major != MIYURA_RIG_ABI_MAJOR)
			{
				return Custom(MIYURA_RIG_CODE_BAD_FLAGS, "miyura.dll does not provide Rig ABI 2.x; re-stage the plugin libraries");
			}
			if (!LibraryMeetsHeader(ver))
			{
				char need[64];
				std::snprintf(need, sizeof need, "Rig ABI %u.%u.%u on core ABI 2.1", MIYURA_RIG_ABI_MAJOR, MIYURA_RIG_ABI_MINOR, MIYURA_RIG_PATCH);
				return Custom(MIYURA_RIG_CODE_BAD_FLAGS, "miyura.dll is " + VersionText(ver) + "; this plugin needs " + need +
				                                             " or later; re-stage the plugin libraries");
			}
			boneNames_ = sk.names;
			std::unordered_map<std::string, int32_t> hostIndex;
			hostIndex.reserve(hostCount);
			for (size_t i = 0; i < hostCount; ++i)
			{
				hostIndex.emplace(sk.names[i], static_cast<int32_t>(i));
			}
			MiyuraRigError err = NewError();
			MiyuraRigStatus st = miyura_rig_create(&ctx_);
			if (st != MIYURA_RIG_OK)
			{
				return Fail(st, err, "create");
			}
			if (!in.rulesJson.empty() && (st = miyura_rig_load_rules(ctx_, in.rulesJson.data(), in.rulesJson.size(), &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "load_rules");
			}
			if (!in.presetsJson.empty() && (st = miyura_rig_load_presets(ctx_, in.presetsJson.data(), in.presetsJson.size(), &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "load_presets");
			}

			const bool assetMode = !in.assetText.empty();
			report_.assetMode = assetMode;
			const uint32_t schema = assetMode ? AssetSchemaVersion(in.assetText) : 0u;
			if (schema == 3u)
			{
				// v3: the rig binds the document to this skeleton by bone name and checks the rest geometry; the compact form is
				// rebuilt from its recipe, the full form runs its stored model. Either way the model is built on return.
				sampleMap_.resize(hostCount);
				for (size_t i = 0; i < hostCount; ++i)
				{
					sampleMap_[i] = static_cast<int32_t>(i);
				}
				const Failure f = LoadSkeleton(in, sk);
				if (!f.Ok())
				{
					return f;
				}
				if ((st = miyura_rig_load_asset_ex(ctx_, in.assetText.data(), in.assetText.size(), nullptr, &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "load_asset");
				}
				return OpenSession(in, sk);
			}
			if (assetMode)
			{
				const Failure mapped = MapAssetBones(in, hostIndex);
				if (!mapped.Ok())
				{
					return mapped;
				}
				if ((st = miyura_rig_load_asset_ex(ctx_, in.assetText.data(), in.assetText.size(), nullptr, &err)) != MIYURA_RIG_OK)
				{
					Failure f = Fail(st, err, "load_asset");
					if (schema == 1u)
					{
						// TODO: offer the migration to profile 3 here.
						f.message += " (v1 asset: open it with the archived 0.1.1 plugin)";
					}
					return f;
				}
			}
			else
			{
				sampleMap_.resize(hostCount);
				for (size_t i = 0; i < hostCount; ++i)
				{
					sampleMap_[i] = static_cast<int32_t>(i);
				}
				const Failure f = Analyse(in, sk, hostIndex);
				if (!f.Ok())
				{
					return f;
				}
			}
			MiyuraRigBuildOptions bo;
			std::memset(&bo, 0, sizeof bo);
			bo.struct_size = sizeof bo;
			bo.flags = in.buildFlags & MIYURA_RIG_BUILD_FLAGS_KNOWN;
			if ((st = miyura_rig_build_model(ctx_, &bo, &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "build_model");
			}
			return OpenSession(in, sk);
		}

		Failure MapAssetBones(const BuildInput& in, const std::unordered_map<std::string, int32_t>& hostIndex)
		{
			if (in.assetBones.empty())
			{
				return Custom(MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND, "asset bone list is empty");
			}
			sampleMap_.clear();
			sampleMap_.reserve(in.assetBones.size());
			std::string missing;
			int misses = 0;
			for (const std::string& name : in.assetBones)
			{
				const auto it = hostIndex.find(name);
				if (it == hostIndex.end())
				{
					if (misses++ < 5)
					{
						missing += (missing.empty() ? "" : ", ") + name;
					}
					continue;
				}
				sampleMap_.push_back(it->second);
			}
			if (misses > 0)
			{
				return Custom(MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND, "asset bones not found in the skeleton: " + missing);
			}
			return Failure();
		}

		Failure Analyse(const BuildInput& in, const SkeletonData& sk, const std::unordered_map<std::string, int32_t>& hostIndex)
		{
			MiyuraRigError err = NewError();
			MiyuraRigStatus st;
			const Failure loaded = LoadSkeleton(in, sk);
			if (!loaded.Ok())
			{
				return loaded;
			}
			if ((st = miyura_rig_set_world_up(ctx_, in.worldUp, &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "set_world_up");
			}
			return AnalyseChains(in, sk, hostIndex);
		}

		/** Host convention + the host skeleton (both asset v3 and analysis start from them). */
		Failure LoadSkeleton(const BuildInput& in, const SkeletonData& sk)
		{
			MiyuraRigError err = NewError();
			MiyuraRigStatus st;
			const MiyuraRigHostConvention conv = UnrealConvention(in.referenceOrigin, in.boneAxis);
			if ((st = miyura_rig_set_host_convention(ctx_, &conv, &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "set_host_convention");
			}
			const size_t n = sk.Count();
			// The mark takes a leaf out of its chain. With a skin the rig sees for itself which ends carry no weight and trims them,
			// and a mark only gets in its way: a column of one skinned bone and an end bone (VRoid short skirts) would be too short
			// and stay rigid, and a strand without any skin would be simulated instead of skipped. A compact asset brings its own.
			// TODO: without a skin (mesh fit off, or the skin cache of another skeleton) such a skirt still stays rigid.
			const uint32_t drop = in.skin && in.skin->VertexCount() > 0 ? MIYURA_RIG_BONE_IS_END : 0u;
			std::vector<MiyuraRigBoneEntry> entries(n);
			for (size_t i = 0; i < n; ++i)
			{
				entries[i].name = sk.names[i].c_str();
				entries[i].name_len = sk.names[i].size();
				entries[i].parent = sk.parents[i];
				entries[i].flags = sk.flags[i] & ~drop;
			}
			MiyuraRigSkeletonDesc sd;
			std::memset(&sd, 0, sizeof sd);
			sd.struct_size = sizeof sd;
			sd.bone_count = static_cast<uint32_t>(n);
			sd.bones = entries.data();
			sd.rest_matrices = sk.restMatrices.data();
			sd.head_positions = sk.heads.data();
			sd.tail_positions = sk.tails.data();
			if ((st = miyura_rig_load_skeleton(ctx_, &sd, &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "load_skeleton");
			}
			return Failure();
		}

		Failure AnalyseChains(const BuildInput& in, const SkeletonData& sk, const std::unordered_map<std::string, int32_t>& hostIndex)
		{
			MiyuraRigError err = NewError();
			MiyuraRigStatus st;
			const size_t n = sk.Count();
			if (in.skin && in.skin->VertexCount() > 0)
			{
				MiyuraRigSkinDesc skd;
				std::memset(&skd, 0, sizeof skd);
				skd.struct_size = sizeof skd;
				skd.vertex_count = static_cast<uint32_t>(in.skin->VertexCount());
				skd.positions = in.skin->positions.data();
				skd.weight_offsets = in.skin->weightOffsets.data();
				skd.weight_bones = in.skin->weightBones.data();
				skd.weights = in.skin->weights.data();
				if ((st = miyura_rig_set_skin(ctx_, &skd, &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "set_skin");
				}
			}
			const Failure decl = ApplyContextDeclarations(in, hostIndex);
			if (!decl.Ok())
			{
				return decl;
			}
			for (const std::string& name : in.manualAddRoots)
			{
				const auto it = hostIndex.find(name);
				if (it != hostIndex.end())
				{
					miyura_rig_manual_add_chain_root(ctx_, static_cast<uint32_t>(it->second));
				}
			}
			for (const std::string& name : in.manualRemoveRoots)
			{
				const auto it = hostIndex.find(name);
				if (it != hostIndex.end())
				{
					miyura_rig_manual_remove_chain_root(ctx_, static_cast<uint32_t>(it->second));
				}
			}
			if ((st = miyura_rig_discover_chains(ctx_, in.stripNames ? MIYURA_RIG_DISCOVER_STRIP_NAMES : 0u, &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "discover_chains");
			}
			uint32_t count = 0;
			miyura_rig_get_chain_count(ctx_, &count);
			for (uint32_t c = 0; c < count; ++c)
			{
				MiyuraRigChainInfo ci;
				std::memset(&ci, 0, sizeof ci);
				ci.struct_size = sizeof ci;
				// a chain the user removed stays removed: a preset assignment would revive it in the rig
				if (miyura_rig_get_chain_info(ctx_, c, &ci) != MIYURA_RIG_OK || ci.root_bone >= n ||
					ci.skip_reason == MIYURA_RIG_SKIP_USER)
				{
					continue;
				}
				for (const ChainOverride& o : in.chainOverrides)
				{
					if (o.rootBone != sk.names[ci.root_bone])
					{
						continue;
					}
					if (!o.presetName.empty())
					{
						int32_t idx = -1;
						if (miyura_rig_find_preset(ctx_, o.presetName.c_str(), &idx) != MIYURA_RIG_OK || idx < 0)
						{
							return Custom(MIYURA_RIG_CODE_NOT_FOUND, "preset not found: " + o.presetName);
						}
						miyura_rig_set_chain_preset(ctx_, c, idx);
					}
					if (o.collision >= 0)
					{
						miyura_rig_set_chain_collision_enabled(ctx_, c, o.collision > 0 ? 1u : 0u);
					}
				}
			}
			return ApplyChainDeclarations(in, sk, hostIndex, count);
		}

		/** Frame interval, extension modes / fields and native colliders: settings of the context, before discovery */
		Failure ApplyContextDeclarations(const BuildInput& in, const std::unordered_map<std::string, int32_t>& hostIndex)
		{
			MiyuraRigError err = NewError();
			MiyuraRigStatus st;
			if (in.nominalFrameDt > 0.0f && (st = miyura_rig_set_nominal_frame_dt(ctx_, in.nominalFrameDt, &err)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "set_nominal_frame_dt");
			}
			for (const ExtensionSetting& e : in.extensionModes)
			{
				if ((st = miyura_rig_set_extension_mode(ctx_, e.id, e.mode, &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "set_extension_mode");
				}
			}
			for (const ExtensionParam& p : in.extensionParams)
			{
				if ((st = miyura_rig_set_extension_param(ctx_, p.id, p.name.data(), p.name.size(), p.values.data(),
				                                         static_cast<uint32_t>(p.values.size()), &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "set_extension_param");
				}
			}
			for (const ColliderSpec& c : in.colliders)
			{
				MiyuraRigColliderDesc d;
				std::memset(&d, 0, sizeof d);
				d.struct_size = sizeof d;
				d.kind = c.kind;
				if (c.bone.empty())
				{
					d.bone = MIYURA_RIG_BONE_NONE;
					d.source_kind = MIYURA_RIG_COLLIDER_SOURCE_WORLD;
				}
				else
				{
					const auto it = hostIndex.find(c.bone);
					if (it == hostIndex.end())
					{
						report_.ignored.push_back("collider bone " + c.bone);
						continue;
					}
					d.bone = static_cast<uint32_t>(it->second);
					d.source_kind = MIYURA_RIG_COLLIDER_SOURCE_HOST;
				}
				d.layer_mask = c.layerMask;
				std::memcpy(d.local, c.local, sizeof d.local);
				std::memcpy(d.p0, c.p0, sizeof d.p0);
				std::memcpy(d.p1, c.p1, sizeof d.p1);
				std::memcpy(d.radii, c.radii, sizeof d.radii);
				d.surface_friction = c.surfaceFriction;
				d.barrier_width = c.barrierWidth;
				d.barrier_stiffness = c.barrierStiffness;
				d.one_sided_margin = c.oneSidedMargin;
				uint32_t id = 0;
				if ((st = miyura_rig_add_collider(ctx_, &d, &id, &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "add_collider");
				}
			}
			for (const ColliderOverrideSpec& o : in.colliderOverrides)
			{
				const auto a = hostIndex.find(o.boneA);
				const auto b = o.boneB.empty() ? hostIndex.end() : hostIndex.find(o.boneB);
				if (a == hostIndex.end() || (!o.boneB.empty() && b == hostIndex.end()))
				{
					report_.ignored.push_back("collider override " + o.boneA + (o.boneB.empty() ? "" : " -> " + o.boneB));
					continue;
				}
				MiyuraRigColliderOverride d;
				std::memset(&d, 0, sizeof d);
				d.struct_size = sizeof d;
				d.bone_a = a->second;
				d.bone_b = o.boneB.empty() ? -1 : b->second;
				d.zone_layer_mask = o.zoneMask;
				d.flags = o.flags;
				d.radius = o.radius;
				d.margin = o.margin;
				if ((st = miyura_rig_set_collider_override(ctx_, &d)) != MIYURA_RIG_OK)
				{
					return MakeFailure(st, NewError(), "set_collider_override");
				}
			}
			return Failure();
		}

		/** Chain filters, reference bones and X2 links: by chain root name, after discovery */
		Failure ApplyChainDeclarations(const BuildInput& in, const SkeletonData& sk, const std::unordered_map<std::string, int32_t>& hostIndex,
		                               uint32_t count)
		{
			if (in.chainFilters.empty() && in.referenceBones.empty() && in.x2Links.empty())
			{
				return Failure();
			}
			std::unordered_map<std::string, uint32_t> chainOf;
			for (uint32_t c = 0; c < count; ++c)
			{
				MiyuraRigChainInfo ci;
				std::memset(&ci, 0, sizeof ci);
				ci.struct_size = sizeof ci;
				if (miyura_rig_get_chain_info(ctx_, c, &ci) == MIYURA_RIG_OK && ci.root_bone < sk.Count())
				{
					chainOf.emplace(sk.names[ci.root_bone], c);
				}
			}
			MiyuraRigError err = NewError();
			MiyuraRigStatus st;
			for (const ChainFilterSpec& f : in.chainFilters)
			{
				const auto it = chainOf.find(f.root);
				if (it == chainOf.end())
				{
					report_.ignored.push_back("chain filter " + f.root);
					continue;
				}
				MiyuraRigChainFilter cf;
				std::memset(&cf, 0, sizeof cf);
				cf.struct_size = sizeof cf;
				cf.flags = f.flags;
				cf.layer_mask = f.layerMask;
				cf.node_exclude_mask = f.nodeExcludeMask;
				if ((st = miyura_rig_set_chain_filter_ex(ctx_, it->second, &cf)) != MIYURA_RIG_OK)
				{
					return MakeFailure(st, NewError(), ("set_chain_filter " + f.root).c_str());
				}
			}
			if (!in.referenceBones.empty())
			{
				std::vector<int32_t> refs(count, -1);
				for (const ReferenceBoneSpec& r : in.referenceBones)
				{
					const auto c = chainOf.find(r.root);
					const auto b = r.bone.empty() ? hostIndex.end() : hostIndex.find(r.bone);
					if (c == chainOf.end() || (!r.bone.empty() && b == hostIndex.end()))
					{
						report_.ignored.push_back("reference bone " + r.root + " -> " + r.bone);
						continue;
					}
					refs[c->second] = r.bone.empty() ? -1 : b->second;
				}
				if ((st = miyura_rig_set_chain_reference_bones(ctx_, refs.data(), count, &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "set_chain_reference_bones");
				}
			}
			if (!in.x2Links.empty())
			{
				std::vector<MiyuraRigX2Link> links;
				for (const X2LinkSpec& l : in.x2Links)
				{
					const auto a = chainOf.find(l.rootA);
					const auto b = chainOf.find(l.rootB);
					if (a == chainOf.end() || b == chainOf.end())
					{
						report_.ignored.push_back("x2 link " + l.rootA + " -> " + l.rootB);
						continue;
					}
					MiyuraRigX2Link x;
					std::memset(&x, 0, sizeof x);
					x.chain_a = a->second;
					x.chain_b = b->second;
					x.first_depth = l.firstDepth;
					x.pair_count = l.pairCount;
					x.stiffness = l.stiffness;
					x.max_stretch_ratio = l.maxStretchRatio;
					links.push_back(x);
				}
				if ((st = miyura_rig_set_x2_links(ctx_, links.data(), static_cast<uint32_t>(links.size()), &err)) != MIYURA_RIG_OK)
				{
					return Fail(st, err, "set_x2_links");
				}
			}
			return Failure();
		}

		Failure OpenSession(const BuildInput& in, const SkeletonData& sk)
		{
			MiyuraRigError err = NewError();
			MiyuraRigSessionConfig cfg;
			miyura_rig_session_config_default(&cfg);
			const SessionSettings& s = in.session;
			cfg.time_policy = s.timePolicy;
			cfg.max_substeps = s.maxSubsteps < 1u ? 1u : (s.maxSubsteps > 64u ? 64u : s.maxSubsteps);
			cfg.input_space = MIYURA_RIG_INPUT_SPACE_ARMATURE;
			cfg.initial_warmup_steps = s.warmupSteps;
			cfg.max_dt_clamp = s.maxDtClamp;
			cfg.flags = s.dropLateTime ? MIYURA_RIG_SESSION_FLAG_DROP_LATE_TIME : 0u;
			cfg.root_linear_inertia_scale = s.rootLinearInertiaScale;
			cfg.root_angular_inertia_scale = s.rootAngularInertiaScale;
			// the build's extension selection and parameter blocks (bit-identical to session_create without extensions)
			MiyuraRigStatus st = miyura_rig_session_create_from_build(ctx_, &cfg, nullptr, &sess_, &err);
			if (st != MIYURA_RIG_OK)
			{
				return Fail(st, err, "session_create");
			}
			std::memset(&info_, 0, sizeof info_);
			info_.struct_size = sizeof info_;
			miyura_rig_session_query_info(sess_, &info_);
			if (info_.skeleton_bone_count != sampleMap_.size())
			{
				return Custom(MIYURA_RIG_CODE_BAD_SKELETON, "session skeleton size does not match the host mapping");
			}
			size_t needed = 0;
			st = miyura_rig_session_get_output_bones(sess_, nullptr, 0, &needed);
			if (st != MIYURA_RIG_OK && st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL)
			{
				return Fail(st, err, "get_output_bones");
			}
			outputBones_.assign(needed, MiyuraRigOutputBone());
			if (needed > 0 && (st = miyura_rig_session_get_output_bones(sess_, outputBones_.data(), needed, &needed)) != MIYURA_RIG_OK)
			{
				return Fail(st, err, "get_output_bones");
			}
			// per-frame buffers: allocated once here
			inMatrices_.assign(sampleMap_.size() * 16u, 0.0);
			for (size_t i = 0; i < sampleMap_.size(); ++i)
			{
				std::memcpy(&inMatrices_[i * 16u], &sk.restMatrices[static_cast<size_t>(sampleMap_[i]) * 16u], sizeof(double) * 16u);
			}
			arm_[0] = arm_[5] = arm_[10] = arm_[15] = 1.0;
			outQuats_.assign(outputBones_.size() * 4u, 0.0f);
			outPositions_.assign(outputBones_.size() * 3u, 0.0f);
			const Failure g = SetGround(in.ground, in.groundHeight, in.groundMargin);
			if (!g.Ok())
			{
				return g;
			}
			FillReport(sk);
			return Failure();
		}

		void FillIdentity()
		{
			InstanceIdentityRecord id;
			std::memset(&id, 0, sizeof id);
			id.struct_size = sizeof id;
			if (miyura_rig_session_query_identity(sess_, reinterpret_cast<struct MiyuraInstanceIdentity*>(&id)) == MIYURA_RIG_OK)
			{
				report_.profileVersion = id.profile_version;
				report_.runMode = id.run_mode;
			}
			DigestRecord dg;
			std::memset(&dg, 0, sizeof dg);
			dg.struct_size = sizeof dg;
			if (miyura_rig_session_query_digests(sess_, reinterpret_cast<struct MiyuraDigestSet*>(&dg)) == MIYURA_RIG_OK)
			{
				const uint8_t* src[3] = {dg.topology, dg.config, dg.params};
				for (int k = 0; k < 3; ++k)
				{
					char hex[65];
					for (int i = 0; i < 32; ++i)
					{
						std::snprintf(hex + 2 * i, 3, "%02x", src[k][i]);
					}
					report_.digests[k] = hex;
				}
			}
			uint32_t ids[16];
			size_t n = 0;
			if (miyura_rig_session_get_extensions(sess_, ids, 16, &n) == MIYURA_RIG_OK)
			{
				const uint32_t count = miyura_rig_extension_count();
				for (size_t k = 0; k < n; ++k)
				{
					std::string key = std::to_string(ids[k]);
					for (uint32_t e = 0; e < count; ++e)
					{
						MiyuraRigExtensionInfo info;
						std::memset(&info, 0, sizeof info);
						info.struct_size = sizeof info;
						if (miyura_rig_get_extension_info(e, &info) == MIYURA_RIG_OK && info.extension_id == ids[k])
						{
							size_t len = 0;
							while (len < sizeof info.key && info.key[len] != '\0')
							{
								++len;
							}
							key.assign(info.key, len);
						}
					}
					report_.extensions.push_back(key);
				}
			}
			MiyuraRigAssetInfo ai;
			std::memset(&ai, 0, sizeof ai);
			ai.struct_size = sizeof ai;
			if (report_.assetMode && miyura_rig_get_asset_info(ctx_, &ai) == MIYURA_RIG_OK)
			{
				report_.assetSchema = ai.reserved[0];
				report_.assetForm = ai.reserved[1];
				report_.assetFlags = ai.flags;
				report_.restWarnCount = ai.rest_warn_count;
				report_.restMaxDevM = ai.rest_max_dev_m;
			}
		}

		void FillReport(const SkeletonData& sk)
		{
			FillIdentity();
			MiyuraRigModelCounts mc;
			std::memset(&mc, 0, sizeof mc);
			mc.struct_size = sizeof mc;
			if (miyura_rig_query_model_counts(ctx_, &mc) == MIYURA_RIG_OK)
			{
				report_.chains = mc.chain_count;
				report_.sheets = mc.sheet_count;
				report_.skippedChains = mc.skipped_chain_count;
				report_.outputBones = mc.output_bone_count;
				report_.chainNodes = mc.total_chain_nodes;
				report_.sheetNodes = mc.total_sheet_nodes;
				report_.colliders = mc.collider_count;
				report_.pushoutRows = mc.diag_pushout_count;
			}
			uint32_t count = 0;
			miyura_rig_get_chain_count(ctx_, &count);
			for (uint32_t c = 0; c < count; ++c)
			{
				MiyuraRigChainInfo ci;
				std::memset(&ci, 0, sizeof ci);
				ci.struct_size = sizeof ci;
				if (miyura_rig_get_chain_info(ctx_, c, &ci) != MIYURA_RIG_OK)
				{
					continue;
				}
				ChainSummary cs;
				const size_t rig = ci.root_bone;
				const int32_t host = rig < sampleMap_.size() ? sampleMap_[rig] : -1;
				cs.root = host >= 0 ? sk.names[static_cast<size_t>(host)] : std::string();
				cs.boneCount = ci.bone_count;
				cs.nodeCount = ci.node_count;
				cs.solverKind = ci.solver_kind;
				cs.skipReason = ci.skip_reason;
				cs.presetIndex = ci.preset_index;
				cs.sheetIndex = ci.sheet_index;
				cs.sheetColumn = ci.sheet_column;
				report_.chainList.push_back(cs);
			}
		}

		MiyuraRigContext* ctx_ = nullptr;
		MiyuraRigSession* sess_ = nullptr;
		MiyuraRigSessionInfo info_{};
		BuildReport report_;
		std::vector<double> inMatrices_;
		double arm_[16] = {};
		std::vector<float> outQuats_;
		std::vector<float> outPositions_;
		std::vector<int32_t> sampleMap_;
		std::vector<std::string> boneNames_;  // host skeleton, for the readable diagnostics
		std::vector<MiyuraRigOutputBone> outputBones_;
	};
}
