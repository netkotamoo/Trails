#pragma once
// ---------------------------------------------------------------------------
// Runtime half of the rider-skin pipeline: turns one baked RDR1 outfit
// (src/bike/rider_data.hpp) into the sixteen per-bone meshes the rig draws.
//
// The offline baker (tools/bake_rider.cpp) has already done the hard part -
// binding every vertex of the authored biker to exactly one of the sixteen
// ragdoll bones and expressing it in that bone's own frame - so all this does
// is decode the file and hand each bone's triangles to the matching MeshData.
// The mesh that comes out drops straight onto bikeRiderMatrices(): the running
// IK pose and the crash pose are the same sixteen bodies, so the drawn rider
// and the simulated rider cannot drift apart.
// ---------------------------------------------------------------------------

#include <array>

#include "bike/rider_rig.hpp"
#include "render/mesh.hpp"

namespace trails {

/**
 * Decodes outfit `outfit` and fills `out` with one MeshData per rig segment
 * (index by RigSegment). Returns false - leaving `out` untouched - if the
 * outfit is out of range, its data is malformed, or any bone came back empty;
 * a missing limb must fail loudly rather than quietly vanish from the rider.
 */
bool loadRiderOutfit(int outfit, std::array<MeshData, kRigSegmentCount>& out);

}  // namespace trails
