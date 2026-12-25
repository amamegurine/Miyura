// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <string>

#include "schema/preset.h"
#include "schema/rules.h"

namespace miyura_rig {

const PresetSet& builtin_presets();  // parsed once; empty when the compiled-in document does not load
const RuleSet& builtin_rules();

// Digest of a preset or rule set: SHA-256 of its canonical text, lowercase hex.
std::string preset_digest(const Preset& p);
std::string rules_digest(const RuleSet& r);

}  // namespace miyura_rig
