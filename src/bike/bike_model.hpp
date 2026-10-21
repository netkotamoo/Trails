#pragma once
#include <glm/glm.hpp>

#include "bike/bike.hpp"
#include "render/mesh.hpp"

namespace trails {

/**
 * Low-poly frame, authored in chassis space (origin at the centre of mass,
 * +X right, +Y up, +Z forward) so it can be posed straight from the simulation
 * state.
 */
void buildBikeFrameMesh(MeshData& out);

/** The rider alone, in the same chassis space, so a crash can throw it clear. */
void buildBikeRiderMesh(MeshData& out);

/** One wheel, centred on its axle, spinning about the chassis local X axis. */
void buildBikeWheelMesh(MeshData& out);

/** World transform of the chassis. */
glm::mat4 bikeFrameMatrix(const Bike& bike);

/** World transform of the rider: follows the chassis, peels off during a crash. */
glm::mat4 bikeRiderMatrix(const Bike& bike);

/** World transform of wheel `index` (0 = rear, 1 = front), spin included. */
glm::mat4 bikeWheelMatrix(const Bike& bike, int index);

}  // namespace trails
