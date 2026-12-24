#pragma once
#include <array>

#include <glm/glm.hpp>

#include "bike/bike.hpp"
#include "bike/rider_rig.hpp"
#include "render/mesh.hpp"

namespace trails {

/**
 * Low-poly frame, authored in chassis space (origin at the centre of mass,
 * +X right, +Y up, +Z forward) so it can be posed straight from the simulation
 * state. The cranks and pedals are separate meshes (below) because they turn.
 */
void buildBikeFrameMesh(MeshData& out);

/** Steered cockpit & fork uppers: stem, bars, grips, brake levers, fork crown
 *  and anodised upper stanchions, authored about the steering pivot. */
void buildBikeSteerMesh(MeshData& out);

/** Telescoping front fork lowers + arch, authored at the front axle origin so
 *  they slide up and down over the upper stanchions with suspension travel. */
void buildBikeForkLowerMesh(MeshData& out);

/** Articulated rear triangle (chainstays, seatstays, linkage) authored about
 *  the bottom-bracket pivot so it swings with rear wheel suspension travel. */
void buildBikeSwingarmMesh(MeshData& out);

/** The cranks: the two arms and the bottom-bracket spindle, authored about the
 *  bottom bracket so a rotation about chassis +X turns them in the pedalling
 *  plane. */
void buildBikeCrankMesh(MeshData& out);

/** One pedal, level, centred on its own origin. Drawn twice - once per crank. */
void buildBikePedalMesh(MeshData& out);

/**
 * The rider, as sixteen separate segment meshes. Each is authored in its own
 * bone's space - origin at the proximal joint, bone axis along local +Y - so it
 * can be dropped straight onto the matching matrix from bikeRiderMatrices with
 * no per-segment fudge. Nothing here is a merged body mesh: the sixteen pieces
 * are exactly the sixteen bodies the crash spawns.
 */
void buildBikeRiderMeshes(std::array<MeshData, kRigSegmentCount>& out);

/** One wheel, centred on its axle, spinning about the chassis local X axis. */
void buildBikeWheelMesh(MeshData& out);

/** World transform of the chassis. */
glm::mat4 bikeFrameMatrix(const Bike& bike);

/**
 * The sixteen world matrices for the rider's limbs: the riding IK pose while on
 * the bike, or the physics pose once the crash has thrown it clear. Both read
 * the same skeleton, so the drawn rider and the simulated rider cannot drift.
 */
void bikeRiderMatrices(const Bike& bike, std::array<glm::mat4, kRigSegmentCount>& out);

/** The same sixteen matrices for an explicit chassis transform and pedal
 *  payload - this is what poses the ghost, which has no Bike of its own. */
void riderMatricesFor(const glm::mat4& chassisFrame, const PedalPayload& pedal,
                      std::array<glm::mat4, kRigSegmentCount>& out);

/** World transform of the cranks, `crankAngle` included. */
glm::mat4 crankMatrixFor(const glm::mat4& chassisFrame, float crankAngle);

/** World transform of one level pedal; `side` is +1 for the rider's left. */
glm::mat4 pedalMatrixFor(const glm::mat4& chassisFrame, float crankAngle, float side);

/** World transform of wheel `index` (0 = rear, 1 = front), spin included. */
glm::mat4 bikeWheelMatrix(const Bike& bike, int index);

/**
 * Loads the baked medium-poly Enduro MTB sub-meshes (assets/enduro_mtb.bk1,
 * converted from enduro_mtb_medium_poly.stl) into frame, steered cockpit,
 * rear wheel and front wheel. Returns false if the blob is absent/corrupt so
 * the caller can fall back to the procedural tubes.
 */
bool loadEnduroBikeMeshes(MeshData& outFrame, MeshData& outSteer,
                          MeshData& outRearWheel, MeshData& outFrontWheel);

/** Exact chassis-space steer pivot for the loaded Enduro MTB mesh (falls back
 *  to kHeadBottom when using the procedural frame). */
glm::vec3 bikeSteerPivotLocal();

/** World transforms for the steered bars/stanchions, telescoping fork lowers,
 *  and pivoting rear swingarm (plus explicit helpers for the ghost rider). */
glm::mat4 bikeSteerMatrix(const Bike& bike);
glm::mat4 bikeSteerMatrixFor(const glm::mat4& chassisFrame, float steerAngle);
glm::mat4 bikeForkLowerMatrix(const Bike& bike);
glm::mat4 bikeForkLowerMatrixFor(const glm::mat4& chassisFrame,
                                 const glm::vec3& frontAxleLocal, float steerAngle);
glm::mat4 bikeSwingarmMatrix(const Bike& bike);
glm::mat4 bikeSwingarmMatrixFor(const glm::mat4& chassisFrame,
                                const glm::vec3& rearAxleLocal);

}  // namespace trails
