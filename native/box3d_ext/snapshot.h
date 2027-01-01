// SPDX-FileCopyrightText: 2026 Peter Alexander
// SPDX-License-Identifier: MIT

// In-place world snapshots: save the complete simulation state of a world and
// later restore it, into the same world or another one, so stepping resumes
// bit-identically to the original run. Built on the serializer Box3D's
// recording player uses for its own seek keyframes.

#pragma once

#include "box3d/base.h"
#include "box3d/id.h"

#include <stdbool.h>
#include <stdint.h>

/// Shared geometry registry for a family of snapshots. Images reference hull,
/// mesh, height field and compound geometry by id into this store instead of
/// carrying it, so a snapshot of a world over a large height field stays small.
/// Thread safe: any number of threads may save and restore through one store.
/// A restored world's mesh and height field shapes point into the store, so it
/// must outlive every world restored from it.
typedef struct b3SnapshotStore b3SnapshotStore;
typedef struct b3GeometrySet b3GeometrySet;

/// Create an empty snapshot store.
B3_API b3SnapshotStore* b3CreateSnapshotStore( void );

/// Destroy a store. Destroy every world restored from it first.
B3_API void b3DestroySnapshotStore( b3SnapshotStore* store );

/// Serialize the complete state of an unlocked world: bodies, shapes, contacts
/// with their warm-start impulses, islands, sleep timers, the broad-phase trees
/// and the id pools. Body, shape and joint user data ride along as raw pointer
/// values. Writes a b3Alloc'd image to *outData and returns its size in bytes;
/// release it with b3FreeSnapshot.
B3_API int b3World_SaveSnapshot( b3WorldId worldId, b3SnapshotStore* store, uint8_t** outData );

/// As b3World_SaveSnapshot, into the caller's buffer: writes the image straight to `dst` and
/// returns its size. When that is more than `capacity`, nothing past the end of `dst` was written
/// and what it holds is no image: the caller grows it and saves again. The bytes are those
/// b3World_SaveSnapshot returns.
B3_API int b3World_SaveSnapshotInto( b3WorldId worldId, b3SnapshotStore* store, uint8_t* dst, int capacity );

/// Lend the store the geometry in `set`: a saved world's shape that uses it (the same address) is
/// interned by reference, neither copied nor hashed. Ids, images and geometry blobs are what they would
/// be without it. The set must stay until the store is destroyed or given another (or NULL), and its
/// geometry until the store and every world restored from it are destroyed.
B3_API void b3SnapshotStore_SetExternalGeometry( b3SnapshotStore* store, const b3GeometrySet* set );

/// Geometry entries the store holds. Images name geometry by id, 0 to this count
/// less one; an entry, once added, never changes.
B3_API int b3SnapshotStore_GeometryCount( b3SnapshotStore* store );

/// Write store geometry entries `first` up to `last` (exclusive) to `dst` when it holds
/// `capacity` bytes or more, and return the blob size either way; -1 for a bad range.
/// With the blobs a store's images were saved through, b3SnapshotStore_LoadGeometry gives
/// another store, in this process or a later one, the same ids, so it restores those images.
B3_API int b3SnapshotStore_SaveGeometry( b3SnapshotStore* store, int first, int last, uint8_t* dst, int capacity );

/// Add the entries of a blob from b3SnapshotStore_SaveGeometry at the ids they had. Entries
/// the store already holds must match byte for byte. Returns false on a corrupt blob, a
/// mismatch, or a blob starting past the store's count (an earlier blob is missing); a corrupt
/// blob adds nothing.
B3_API bool b3SnapshotStore_LoadGeometry( b3SnapshotStore* store, const uint8_t* src, int size );

/// Release an image returned by b3World_SaveSnapshot.
B3_API void b3FreeSnapshot( uint8_t* data, int size );

/// Replace the whole simulation state of an unlocked world with an image saved
/// through the same store. The world keeps its id, so body/shape/joint ids from
/// the saving world are valid here once their world field names this world.
/// Stepping afterwards reproduces the saving world's steps exactly.
/// Returns false on a corrupt or incompatible image; the world is then in an
/// unspecified state and should be destroyed.
B3_API bool b3World_RestoreSnapshot( b3WorldId worldId, b3SnapshotStore* store, const uint8_t* data, int size );
