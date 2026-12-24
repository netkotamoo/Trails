#pragma once
// ---------------------------------------------------------------------------
// The baked rider outfits, compiled into the game.
//
// The mirror image of world/map_blob.hpp. CMakeLists.txt reads
// assets/rider_0*.rdr at configure time and generates the definition of
// `outfit`, so the outfits travel inside the binary: there is no asset folder
// to lose, and the headless self-test - which runs inside a host process that
// knows nothing about this project - can still reach them. Nothing in this
// header is hand-written rider data.
// ---------------------------------------------------------------------------

namespace trails::riderblob {

/**
 * One embedded file, held as hex text. The concatenation of the `chunkCount`
 * literals in `chunks` is `bytes * 2` hex digits, i.e. `bytes` bytes. Chunking
 * keeps every single string literal well under the compiler's length cap.
 */
struct Blob {
  const char* const* chunks;
  int chunkCount;
  int bytes;
};

/** How many outfits were baked: assets/rider_01.rdr .. rider_05.rdr. */
inline constexpr int kOutfitCount = 5;

/** One baked outfit (the RDR1 file in src/bike/rider_data.hpp). */
Blob outfit(int index);

}  // namespace trails::riderblob
