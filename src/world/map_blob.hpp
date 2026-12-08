#pragma once
// ---------------------------------------------------------------------------
// The baked park data, compiled into the game.
//
// CMakeLists.txt reads assets/*.map at configure time and generates the
// definitions of the functions below, so the parks travel inside the
// binary: there is no asset folder to lose, and the headless self-test - which
// runs inside a host process that knows nothing about this project - can still
// find them. Nothing in this header is hand-written park data.
// ---------------------------------------------------------------------------

namespace trails::mapblob {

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

Blob slopestyle();
Blob downhill();
Blob alpine();

}  // namespace trails::mapblob
