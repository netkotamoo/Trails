#include "app/app.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "bike/bike.hpp"
#include "bike/bike_model.hpp"
#include "camera/chase_camera.hpp"
#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "input/input.hpp"
#include "render/gl_core.hpp"
#include "render/mesh.hpp"
#include "render/renderer.hpp"
#include "world/environment.hpp"
#include "world/terrain.hpp"

namespace trails {
namespace {

/** A little way down the flat trailhead staging area, pointing downhill. */
glm::vec3 spawnPoint() {
  return glm::vec3(0.0f, 0.0f, park::kTrailheadZ + 26.0f);
}

void glfwErrorCallback(int code, const char* description) {
  std::fprintf(stderr, "[glfw] error %d: %s\n", code, description);
}

std::string glfwErrorText() {
  const char* description = nullptr;
  glfwGetError(&description);
  return description != nullptr ? std::string(description) : std::string("unknown error");
}

std::string number(float value) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.3f", static_cast<double>(value));
  return std::string(buffer);
}

// ---------------------------------------------------------------------------
// --selftest: exercises the simulation with no window and no GPU needed.
// ---------------------------------------------------------------------------
int runSelfTest() {
  int failures = 0;
  const auto report = [&failures](const char* label, bool ok, const std::string& detail) {
    std::printf("  [%s] %-56s %s\n", ok ? "ok  " : "FAIL", label, detail.c_str());
    if (!ok) ++failures;
  };

  std::printf("Trails self-test\n");

  // --- Maths ---------------------------------------------------------------
  {
    const glm::quat q = math::quatFromBasis(glm::vec3(0.0f, 0.0f, 1.0f),
                                            glm::vec3(0.0f, 1.0f, 0.0f));
    report("quatFromBasis builds a proper (non-mirrored) rotation",
           std::abs(q.w) > 0.9999f, "w = " + number(q.w));
  }

  // --- Terrain -------------------------------------------------------------
  {
    const float topY = terrain::height(0.0f, park::kTrailheadZ);
    const float bottomY = terrain::height(0.0f, park::kFinishZ);
    report("terrain descends from trailhead to finish", bottomY < topY - 40.0f,
           "top " + number(topY) + " m -> bottom " + number(bottomY) + " m");

    bool matches = true;
    bool alwaysHits = true;
    for (int i = 0; i < 64; ++i) {
      const float x = -140.0f + 4.4f * static_cast<float>(i);
      const float z = park::kTrailheadZ + 6.0f * static_cast<float>(i);
      const float h = terrain::height(x, z);
      const terrain::RayHit hit =
          terrain::raycast(glm::vec3(x, h + 30.0f, z), glm::vec3(0.0f, -1.0f, 0.0f), 200.0f);
      if (!hit.hit) alwaysHits = false;
      else if (std::abs(hit.point.y - h) > 0.05f) matches = false;
    }
    report("a long downward raycast never tunnels through the ground", alwaysHits, "64 samples");
    report("raycast contact point agrees with terrain::height()", matches, "64 samples");
  }

  // --- The bike at rest ----------------------------------------------------
  const float restHeight = Bike::restHeightAboveGround();
  {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    for (int i = 0; i < 600; ++i) bike.step(BikeInput{}, sim::kFixedDt);  // 5 s
    const float groundY = terrain::height(bike.position().x, bike.position().z);
    const float clearance = bike.position().y - groundY;
    report("the bike settles on the ground instead of sinking or floating",
           !bike.airborne() && std::abs(clearance - restHeight) < 0.15f,
           "clearance " + number(clearance) + " m, expected " + number(restHeight) + " m");
  }

  // --- Riding --------------------------------------------------------------
  {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    BikeInput input;
    input.throttle = 1.0f;

    float worstClearance = 1e9f;
    float peakSpeed = 0.0f;
    for (int i = 0; i < 960; ++i) {  // 8 s
      bike.step(input, sim::kFixedDt);
      const float groundY = terrain::height(bike.position().x, bike.position().z);
      worstClearance = std::min(worstClearance, bike.position().y - groundY);
      peakSpeed = std::max(peakSpeed, bike.speed());
    }

    const float downhill = bike.position().z - spawnPoint().z;
    report("pedalling accelerates the bike down the hill",
           bike.speed() > 8.0f && downhill > 25.0f,
           "speed " + number(bike.speed()) + " m/s, travelled " + number(downhill) + " m");
    report("the bike never sinks through the terrain while riding",
           worstClearance > 0.4f, "worst clearance " + number(worstClearance) + " m");
    report("speed respects the arcade cap",
           peakSpeed <= bike::kMaxSpeed + 0.5f, "peak " + number(peakSpeed) + " m/s");
  }

  // --- Steering and lean ---------------------------------------------------
  {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    BikeInput drive;
    drive.throttle = 1.0f;
    for (int i = 0; i < 240; ++i) bike.step(drive, sim::kFixedDt);  // 2 s to get rolling

    const float yawBefore = bike.yaw();
    BikeInput turn = drive;
    turn.steer = 1.0f;  // right
    // 0.75 s of full lock: long enough for the turn to be unmistakable, short
    // enough that the heading cannot spin past the half-turn that made this
    // check meaningless before.
    for (int i = 0; i < 90; ++i) bike.step(turn, sim::kFixedDt);

    // Compare headings, not raw 3D forward vectors: the bike is banked over on
    // the hillside, so its forward vector is pitched as well as turned.
    const glm::vec3 fwd = bike.forward();
    const glm::vec3 flat = glm::normalize(glm::vec3(fwd.x, 0.0f, fwd.z));
    // Facing +Z, the rider's right is -X, so a right turn drives heading.x down.
    const float headingX = flat.x;

    report("a right-hand steer input turns the bike to its right",
           (bike.yaw() - yawBefore) < -0.2f && headingX < -0.15f,
           "yaw " + number(bike.yaw() - yawBefore) + " rad, heading.x " +
               number(headingX));
    report("the bike leans into the turn", bike.leanAngle() > 0.05f,
           "lean " + number(bike.leanAngle()) + " rad");
  }

  // --- Reset ---------------------------------------------------------------
  {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    BikeInput drive;
    drive.throttle = 1.0f;
    for (int i = 0; i < 480; ++i) bike.step(drive, sim::kFixedDt);
    BikeInput respawn;
    respawn.reset = true;
    bike.step(respawn, sim::kFixedDt);
    report("a reset puts the bike back on the trailhead",
           std::abs(bike.position().z - spawnPoint().z) < 0.01f && bike.speed() < 0.01f,
           "z " + number(bike.position().z) + " m, speed " + number(bike.speed()) + " m/s");
  }

  // --- Milestone 3: the three-factor landing rule --------------------------
  {
    LandingSample clean;
    clean.upAngle = 0.15f;
    clean.headingError = 0.10f;
    clean.impactSpeed = 3.0f;
    clean.spinRate = 1.0f;
    report("a tidy landing is judged clean", !Bike::judgeLanding(clean).crash,
           "up 0.15 rad, heading 0.10 rad, impact 3.0 m/s");

    LandingSample graze = clean;
    graze.headingError = 1.40f;  // badly crossed up...
    graze.spinRate = 9.0f;       // ...and still rotating...
    graze.impactSpeed = 2.5f;    // ...but only just brushed the ground
    report("brushing the ground slowly can never crash",
           !Bike::judgeLanding(graze).crash,
           "heading 1.40 rad and spin 9.0 rad/s, both at 2.5 m/s");

    LandingSample badUp = clean;
    badUp.upAngle = 1.20f;  // 69 deg, well past the 45 deg limit
    const LandingVerdict upVerdict = Bike::judgeLanding(badUp);
    report("lifting more than 45 deg off the surface crashes (factor 1)",
           upVerdict.crash && upVerdict.factor == LandingFactor::kUpAlignment,
           "up 1.20 rad");

    LandingSample badHeading = clean;
    badHeading.headingError = 1.40f;
    badHeading.impactSpeed = 6.0f;
    const LandingVerdict headingVerdict = Bike::judgeLanding(badHeading);
    report("landing sideways at speed crashes (factor 2)",
           headingVerdict.crash && headingVerdict.factor == LandingFactor::kHeading,
           "heading 1.40 rad at 6.0 m/s");

    LandingSample badImpact = clean;
    badImpact.impactSpeed = 12.0f;
    const LandingVerdict impactVerdict = Bike::judgeLanding(badImpact);
    report("slamming in too hard crashes (factor 3a)",
           impactVerdict.crash && impactVerdict.factor == LandingFactor::kImpactSpeed,
           "impact 12.0 m/s");

    LandingSample badSpin = clean;
    badSpin.spinRate = 9.0f;
    badSpin.impactSpeed = 6.0f;
    const LandingVerdict spinVerdict = Bike::judgeLanding(badSpin);
    report("still spinning hard when the wheels touch crashes (factor 3b)",
           spinVerdict.crash && spinVerdict.factor == LandingFactor::kResidualSpin,
           "spin 9.0 rad/s at 6.0 m/s");
  }

  // A scripted hop: settle, charge the springs, let go, then hold `air` for
  // 0.4 s of airborne authority. Everything about the jump is deterministic,
  // so the axis checks below can share it.
  const auto jumpWith = [](const BikeInput& air) {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);  // settle
    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 40; ++i) bike.step(charge, sim::kFixedDt);
    bike.step(BikeInput{}, sim::kFixedDt);                                 // release
    for (int i = 0; i < 30; ++i) bike.step(BikeInput{}, sim::kFixedDt);    // airborne
    for (int i = 0; i < 48; ++i) bike.step(air, sim::kFixedDt);            // 0.4 s held
    return bike;
  };

  // --- Milestone 3: the preload jump ---------------------------------------
  {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);

    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 48; ++i) bike.step(charge, sim::kFixedDt);
    report("holding preload charges the jump to full", bike.preloadCharge() > 0.99f,
           "charge " + number(bike.preloadCharge()));

    float peakClearance = 0.0f;
    for (int i = 0; i < 120; ++i) {
      bike.step(BikeInput{}, sim::kFixedDt);  // release on the first tick
      peakClearance = std::max(
          peakClearance,
          bike.position().y - terrain::height(bike.position().x, bike.position().z));
    }
    report("releasing a charged preload pops the bike off the ground",
           peakClearance > restHeight + 1.0f,
           "peak " + number(peakClearance) + " m, rest height " + number(restHeight) + " m");
  }

  // --- Milestone 3: mid-air control ----------------------------------------
  {
    const Bike neutral = jumpWith(BikeInput{});
    BikeInput pitch;
    pitch.pitch = 1.0f;  // nose down
    BikeInput roll;
    roll.roll = 1.0f;  // whip over
    BikeInput spin;
    spin.spin = 1.0f;  // flat spin

    const Bike pitched = jumpWith(pitch);
    const Bike rolled = jumpWith(roll);
    const Bike spun = jumpWith(spin);

    const auto swing = [](const glm::vec3& a, const glm::vec3& b) {
      return std::acos(math::clamp(glm::dot(a, b), -1.0f, 1.0f));
    };
    const auto flatHeading = [](const glm::vec3& f) {
      return glm::normalize(glm::vec3(f.x, 0.0f, f.z));
    };

    report("mid-air pitch control tips the bike over",
           swing(neutral.up(), pitched.up()) > 0.35f,
           "up swung " + number(swing(neutral.up(), pitched.up())) + " rad");
    report("mid-air roll control whips the bike over",
           swing(neutral.up(), rolled.up()) > 0.35f,
           "up swung " + number(swing(neutral.up(), rolled.up())) + " rad");
    report("mid-air spin control yaws the bike flat",
           swing(flatHeading(neutral.forward()), flatHeading(spun.forward())) > 0.35f,
           "heading swung " + number(swing(flatHeading(neutral.forward()),
                                           flatHeading(spun.forward()))) + " rad");
  }

  // --- Milestone 3: the tuck ----------------------------------------------
  {
    const auto run = [](bool tucked) {
      Bike bike;
      bike.reset(spawnPoint(), 0.0f);
      BikeInput input;
      input.throttle = 1.0f;
      input.tuck = tucked;
      float peak = 0.0f;
      for (int i = 0; i < 1440; ++i) {  // 12 s down the hill
        bike.step(input, sim::kFixedDt);
        peak = std::max(peak, bike.speed());
      }
      return peak;
    };
    const float upright = run(false);
    const float tucked = run(true);
    report("tucking raises the speed the bike can hold",
           tucked > upright + 0.5f,
           "tucked " + number(tucked) + " m/s vs upright " + number(upright) + " m/s");
  }

  // --- Milestone 3: crash, tumble, respawn ---------------------------------
  {
    Bike bike;
    bike.reset(spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);

    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 40; ++i) bike.step(charge, sim::kFixedDt);
    bike.step(BikeInput{}, sim::kFixedDt);  // release

    // Whip the bike onto its side in the air: with the wheels no longer pointing
    // at the ground it can only ever land on the frame, which is a crash.
    BikeInput whip;
    whip.roll = 1.0f;
    int crashStep = -1;
    for (int i = 0; i < 600 && crashStep < 0; ++i) {
      bike.step(whip, sim::kFixedDt);
      if (bike.crashed()) crashStep = i;
    }
    report("landing sideways is called a crash", crashStep >= 0,
           crashStep >= 0 ? "after " + number(crashStep * sim::kFixedDt) + " s"
                          : "no crash in 5 s");

    int respawnStep = -1;
    float lowestAlpha = 1.0f;
    for (int i = 0; i < 600 && respawnStep < 0; ++i) {
      bike.step(BikeInput{}, sim::kFixedDt);
      if (bike.crashed()) {
        lowestAlpha = std::min(lowestAlpha, bike.crashAlpha());
      } else {
        respawnStep = i;
      }
    }
    const float respawnDelay = respawnStep >= 0 ? respawnStep * sim::kFixedDt : 0.0f;
    report("the tumble runs its course then respawns at the trailhead",
           respawnStep >= 0 && std::abs(bike.position().z - spawnPoint().z) < 0.01f &&
               respawnDelay > bike::kTumbleDuration &&
               respawnDelay < bike::kRespawnDelay + 0.1f,
           "respawn " + number(respawnDelay) + " s after the crash, z " +
               number(bike.position().z) + " m");
    report("the crashed rider fades out before the respawn",
           lowestAlpha < 0.05f, "lowest alpha " + number(lowestAlpha));
  }

  std::printf("%s (%d failure%s)\n", failures == 0 ? "PASSED" : "FAILED", failures,
              failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}

// ---------------------------------------------------------------------------
// The game itself.
// ---------------------------------------------------------------------------
int runGame(const AppConfig& config) {
  glfwSetErrorCallback(glfwErrorCallback);
  if (glfwInit() != GLFW_TRUE) {
    std::fprintf(stderr, "[app] glfwInit failed: %s\n", glfwErrorText().c_str());
    return 1;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_SAMPLES, 4);
  glfwWindowHint(GLFW_DEPTH_BITS, 24);

  GLFWwindow* window =
      glfwCreateWindow(config.width, config.height, "Trails", nullptr, nullptr);
  if (window == nullptr) {
    std::fprintf(stderr, "[app] could not create a window: %s\n", glfwErrorText().c_str());
    glfwTerminate();
    return 1;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  glfwSetWindowSizeLimits(window, 960, 540, GLFW_DONT_CARE, GLFW_DONT_CARE);

  if (!gl::loadFunctions()) {
    std::fprintf(stderr, "[app] OpenGL 3.3 entry points are unavailable.\n");
    glfwDestroyWindow(window);
    glfwTerminate();
    return 1;
  }

  std::printf("[app] OpenGL %s | %s\n",
              reinterpret_cast<const char*>(glGetString(GL_VERSION)),
              reinterpret_cast<const char*>(glGetString(GL_RENDERER)));

  Renderer renderer;
  if (!renderer.init()) {
    std::fprintf(stderr, "[app] renderer initialisation failed.\n");
    glfwDestroyWindow(window);
    glfwTerminate();
    return 1;
  }

  Mesh terrainMesh;
  {
    MeshData data;
    terrain::buildMesh(data);
    std::printf("[app] terrain mesh: %zu triangles\n", data.indices.size() / 3);
    terrainMesh.upload(data);
  }

  Mesh bikeFrameMesh;
  Mesh bikeRiderMesh;
  Mesh bikeWheelMesh;
  {
    MeshData data;
    buildBikeFrameMesh(data);
    bikeFrameMesh.upload(data);
    data.clear();
    buildBikeRiderMesh(data);
    bikeRiderMesh.upload(data);
    data.clear();
    buildBikeWheelMesh(data);
    bikeWheelMesh.upload(data);
  }

  Bike bike;
  bike.reset(spawnPoint(), 0.0f);

  ChaseCamera chase;
  chase.reset(bike);

  Input input;
  input.init(window);

  double previousTime = glfwGetTime();
  double accumulator = 0.0;
  float previousImpact = 0.0f;
  bool wasCrashed = false;

  while (glfwWindowShouldClose(window) != GLFW_TRUE && !input.quitRequested()) {
    glfwPollEvents();

    const double now = glfwGetTime();
    double elapsed = now - previousTime;
    previousTime = now;
    if (elapsed > 0.25) elapsed = 0.25;  // a stall should not teleport the bike
    const float frameDt = static_cast<float>(elapsed);

    input.update(frameDt);

    // --- Fixed-timestep simulation, decoupled from the framerate -----------
    const BikeInput bikeInput = input.bikeInput();
    accumulator += elapsed;
    int steps = 0;
    while (accumulator >= sim::kFixedDt && steps < sim::kMaxSteps) {
      bike.step(bikeInput, sim::kFixedDt);
      accumulator -= sim::kFixedDt;
      ++steps;
    }
    if (steps >= sim::kMaxSteps) accumulator = 0.0;  // drop the backlog, stay real-time

    // --- Feedback ---------------------------------------------------------
    const float impact = bike.lastLandingImpact();
    if (impact > 3.0f && std::abs(impact - previousImpact) > 0.25f) {
      chase.addShake(math::clamp(impact / 26.0f, 0.0f, 0.8f));
    }
    previousImpact = impact;

    // A crash is one big hit, not a run of small ones.
    if (bike.crashed() && !wasCrashed) chase.addShake(0.9f);
    wasCrashed = bike.crashed();

    chase.update(bike, frameDt);

    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    if (framebufferWidth <= 0 || framebufferHeight <= 0) continue;  // minimised

    renderer.setViewport(framebufferWidth, framebufferHeight);

    const glm::mat4 bikeModel = bikeFrameMatrix(bike);
    const glm::mat4 riderModel = bikeRiderMatrix(bike);
    const glm::mat4 rearWheelModel = bikeWheelMatrix(bike, 0);
    const glm::mat4 frontWheelModel = bikeWheelMatrix(bike, 1);
    const glm::mat4 identity(1.0f);
    const float riderAlpha = bike.crashAlpha();

    renderer.beginShadowPass(bike.position());
    renderer.drawShadowCaster(terrainMesh, identity);
    renderer.drawShadowCaster(bikeFrameMesh, bikeModel);
    renderer.drawShadowCaster(bikeWheelMesh, rearWheelModel);
    renderer.drawShadowCaster(bikeWheelMesh, frontWheelModel);
    // Once the fade starts the bike is on its way out, so its shadow goes with it.
    if (riderAlpha >= 1.0f) renderer.drawShadowCaster(bikeRiderMesh, riderModel);
    renderer.endShadowPass();

    const float aspect =
        static_cast<float>(framebufferWidth) / static_cast<float>(framebufferHeight);
    renderer.beginFrame(chase.view(aspect));
    renderer.drawMesh(terrainMesh, identity);
    renderer.drawMesh(bikeFrameMesh, bikeModel, riderAlpha);
    renderer.drawMesh(bikeRiderMesh, riderModel, riderAlpha);
    renderer.drawMesh(bikeWheelMesh, rearWheelModel, riderAlpha);
    renderer.drawMesh(bikeWheelMesh, frontWheelModel, riderAlpha);
    renderer.endFrame();

    glfwSwapBuffers(window);
  }

  // Release every GL object while the context is still current.
  bikeWheelMesh.destroy();
  bikeRiderMesh.destroy();
  bikeFrameMesh.destroy();
  terrainMesh.destroy();
  renderer.shutdown();

  glfwDestroyWindow(window);
  glfwTerminate();
  return 0;
}

}  // namespace

int runApp(const AppConfig& config) {
  return config.selfTest ? runSelfTest() : runGame(config);
}

}  // namespace trails
