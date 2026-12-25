// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "state/myr_ext.h"

namespace miyura {

// Truncate interpolation of root slot r: every substep of this frame starts from this frame's transform. The
// committed previous root is not touched. Takes effect only when called at FJ.
void ext_truncate_root(const ExtCall& x, uint32_t r);
// Truncate interpolation of collider k: every substep starts from this frame's endpoints and transform. The committed
// collider record is not touched.
void ext_truncate_collider(const ExtCall& x, uint32_t k);
// Rigid carry of chain c: every node (node 0 included) x' = R1 (R0^T (x - t0)) + t1 for p and p_prev, R1 (R0^T v) for
// v and the previous segment direction, and the output matrices left-multiplied by T1 T0^-1. T0 is the root slot's
// interpolation start at the call (this frame's transform when truncated), T1 this frame's transform.
void ext_rigid_carry_chain(const ExtCall& x, uint32_t c);
// Re-home chain c: the rest pose under this frame's root transform (no RESET_TO_POSE), zero velocity, p_prev = p,
// side signs cleared, output matrices rebuilt. Nothing else changes.
void ext_rehome_chain(const ExtCall& x, uint32_t c);
// Rigid carry of sheet s by its root slot: every particle (virtual and pinned included) p and p_prev as for a chain
// (the sheet velocity is p - p_prev), the bone output matrices left-multiplied by T1 T0^-1; contact flags kept.
// A sheet with column attach is carried per column instead, by the motion of each real column's attach frame (the
// slot frame for a rotation column, the sheet root shifted by the slot's translation otherwise, the sheet root for a
// column without slot): a particle relative to its attach point, x' = A1 + D (x - A0), with A0 / A1 its attach point
// before / after and D its columns' direction carries blended by its attach weight (a particle on its attach point
// stays on it); the bones of real column c by column c's carry. The action record keeps one net transform per real
// column for such a sheet (ext_sheet_column_net_carry); its sheet-level entry follows the sheet root slot.
void ext_rigid_carry_sheet(const ExtCall& x, uint32_t s);
// Re-home sheet s: the rest pose under this frame's transforms (no RESET_TO_POSE), p_prev = p, contact flags cleared,
// bone output matrices rebuilt. Nothing else changes.
void ext_rehome_sheet(const ExtCall& x, uint32_t s);
// Holds object o (chains first, then sheets) for this frame: every substep shows it the root slots and the colliders at
// this frame's final transforms (ObjectWorld). For an object re-homed or carried there at this FJ.
void ext_hold_object(const ExtCall& x, size_t o);

// the action record, read by any hook after FJ in the same call (outside it: nothing truncated, no
// re-home, identity). A rigid carry left-multiplies its T1 T0^-1 onto the object's net transform; a re-home sets the
// flag and resets the net transform to identity, later carries accumulate again.
void ext_actions_begin(ExtRuntime& rt);  // core: at the FJ of a regular frame
bool ext_root_truncated(const ExtCall& x, uint32_t r);
bool ext_collider_truncated(const ExtCall& x, uint32_t k);
bool ext_chain_rehomed(const ExtCall& x, uint32_t c);
bool ext_sheet_rehomed(const ExtCall& x, uint32_t s);
M4 ext_chain_net_carry(const ExtCall& x, uint32_t c);
M4 ext_sheet_net_carry(const ExtCall& x, uint32_t s);
// Net transform of real column c of sheet s: per column for a sheet with column attach (each carry left-multiplies
// that column's attach-frame motion F1 F0^-1), the sheet's own for any other sheet. Re-home resets every column.
M4 ext_sheet_column_net_carry(const ExtCall& x, uint32_t s, uint32_t c);

}  // namespace miyura
