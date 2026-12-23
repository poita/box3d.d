// SPDX-FileCopyrightText: 2026 Peter Alexander
// SPDX-License-Identifier: MIT

#include "snapshot.h"

#include "box3d/box3d.h"

#include "body.h"
#include "core.h"
#include "joint.h"
#include "physics_world.h"
#include "recording.h"
#include "recording_replay.h"
#include "shape.h"
#include "world_snapshot.h"

#include <string.h>

struct b3SnapshotStore
{
	// Owns the geometry registry that images reference by id.
	b3Recording* rec;

	// Restore-side view of the registry, one slot per entry. Slots borrow the
	// entry bytes; `live` holds a compound decoded on first use.
	b3RegistrySlot* slots;
	int slotCount;
	int slotCapacity;

	// Serializer output, reused by every save so it grows only past the largest image saved.
	b3RecBuffer scratch;

	b3Mutex* lock;
};

// Image layout: header, the three user-data tables (one pointer per slot of
// the body, shape and joint arrays), then the Box3D world image.
typedef struct b3SnapshotHeader
{
	uint32_t magic;
	int bodyCount;
	int shapeCount;
	int jointCount;
	int imageSize;
	int reserved;
} b3SnapshotHeader;

#define B3_SNAPSHOT_MAGIC 0x50414E53u // "SNAP"

b3SnapshotStore* b3CreateSnapshotStore( void )
{
	b3SnapshotStore* store = (b3SnapshotStore*)b3AllocZeroed( sizeof( b3SnapshotStore ) );
	store->rec = b3CreateRecording( 0 );
	store->lock = b3CreateMutex();
	return store;
}

void b3DestroySnapshotStore( b3SnapshotStore* store )
{
	if ( store == NULL )
	{
		return;
	}
	for ( int i = 0; i < store->slotCount; ++i )
	{
		b3RegistrySlot* slot = store->slots + i;
		if ( slot->live != NULL )
		{
			b3Free( slot->live, (size_t)slot->byteCount );
		}
	}
	if ( store->slots != NULL )
	{
		b3Free( store->slots, (size_t)store->slotCapacity * sizeof( b3RegistrySlot ) );
	}
	b3RecBufFree( &store->scratch );
	b3DestroyRecording( store->rec );
	b3DestroyMutex( store->lock );
	b3Free( store, sizeof( b3SnapshotStore ) );
}

// Extend the slot view to cover registry entries interned since the last
// restore. Caller holds the lock.
static void b3SyncSlots( b3SnapshotStore* store )
{
	const b3GeometryRegistry* reg = &store->rec->registry;
	if ( reg->count > store->slotCapacity )
	{
		int newCap = reg->count < 16 ? 16 : reg->count * 2;
		store->slots = (b3RegistrySlot*)b3GrowAlloc( store->slots, store->slotCapacity * (int)sizeof( b3RegistrySlot ),
													 newCap * (int)sizeof( b3RegistrySlot ) );
		store->slotCapacity = newCap;
	}
	for ( int i = store->slotCount; i < reg->count; ++i )
	{
		const b3GeometryEntry* entry = reg->entries + i;
		b3RegistrySlot* slot = store->slots + i;
		slot->kind = entry->kind;
		slot->byteCount = entry->byteCount;
		slot->bytes = entry->bytes;
		slot->live = NULL;
	}
	store->slotCount = reg->count;
}

// Serialize `world` into the store's scratch buffer and fill `hdr`; returns the full image size.
// Caller holds the store lock.
static size_t b3SerializeToScratch( b3World* world, b3SnapshotStore* store, b3SnapshotHeader* hdr )
{
	store->scratch.size = 0;
	b3SerializeWorld( world, &store->scratch, store->rec );

	memset( hdr, 0, sizeof( *hdr ) );
	hdr->magic = B3_SNAPSHOT_MAGIC;
	hdr->bodyCount = world->bodies.count;
	hdr->shapeCount = world->shapes.count;
	hdr->jointCount = world->joints.count;
	hdr->imageSize = store->scratch.size;

	size_t tables = ( (size_t)hdr->bodyCount + (size_t)hdr->shapeCount + (size_t)hdr->jointCount ) * sizeof( void* );
	return sizeof( *hdr ) + tables + (size_t)hdr->imageSize;
}

// Write the image: header, the three user-data tables, then the scratch buffer.
// Caller holds the store lock.
static void b3WriteImage( const b3World* world, const b3SnapshotStore* store, const b3SnapshotHeader* hdr, uint8_t* out )
{
	uint8_t* p = out;
	memcpy( p, hdr, sizeof( *hdr ) );
	p += sizeof( *hdr );
	for ( int i = 0; i < hdr->bodyCount; ++i, p += sizeof( void* ) )
	{
		memcpy( p, &world->bodies.data[i].userData, sizeof( void* ) );
	}
	for ( int i = 0; i < hdr->shapeCount; ++i, p += sizeof( void* ) )
	{
		memcpy( p, &world->shapes.data[i].userData, sizeof( void* ) );
	}
	for ( int i = 0; i < hdr->jointCount; ++i, p += sizeof( void* ) )
	{
		memcpy( p, &world->joints.data[i].userData, sizeof( void* ) );
	}
	if ( hdr->imageSize > 0 )
	{
		memcpy( p, store->scratch.data, (size_t)hdr->imageSize );
	}
}

int b3World_SaveSnapshot( b3WorldId worldId, b3SnapshotStore* store, uint8_t** outData )
{
	b3World* world = b3GetWorldFromId( worldId );
	B3_ASSERT( world != NULL && world->locked == false );

	b3SnapshotHeader hdr;
	b3LockMutex( store->lock );
	size_t total = b3SerializeToScratch( world, store, &hdr );
	uint8_t* out = (uint8_t*)b3Alloc( total );
	b3WriteImage( world, store, &hdr, out );
	b3UnlockMutex( store->lock );

	*outData = out;
	return (int)total;
}

int b3World_SaveSnapshotInto( b3WorldId worldId, b3SnapshotStore* store, uint8_t* dst, int capacity )
{
	b3World* world = b3GetWorldFromId( worldId );
	B3_ASSERT( world != NULL && world->locked == false );

	b3SnapshotHeader hdr;
	b3LockMutex( store->lock );
	size_t total = b3SerializeToScratch( world, store, &hdr );
	if ( dst != NULL && total <= (size_t)capacity )
	{
		b3WriteImage( world, store, &hdr, dst );
	}
	b3UnlockMutex( store->lock );
	return (int)total;
}

void b3SnapshotStore_SetExternalGeometry( b3SnapshotStore* store, const b3GeometrySet* set )
{
	b3LockMutex( store->lock );
	b3Recording_SetExternalGeometry( store->rec, set );
	b3UnlockMutex( store->lock );
}

int b3SnapshotStore_GeometryCount( b3SnapshotStore* store )
{
	b3LockMutex( store->lock );
	int count = store->rec->registry.count;
	b3UnlockMutex( store->lock );
	return count;
}

// Geometry blob: { u32 magic, u32 first, u32 count }, then per entry
// { u8 kind, u32 byteCount, u64 contentHash, bytes }, little-endian.
#define B3_GEOMETRY_BLOB_MAGIC 0x4D4F4547u // "GEOM"
#define B3_GEOMETRY_BLOB_HEADER 12
#define B3_GEOMETRY_BLOB_ENTRY 13

int b3SnapshotStore_SaveGeometry( b3SnapshotStore* store, int first, int last, uint8_t* dst, int capacity )
{
	b3LockMutex( store->lock );
	const b3GeometryRegistry* reg = &store->rec->registry;
	if ( first < 0 || last < first || last > reg->count )
	{
		b3UnlockMutex( store->lock );
		return -1;
	}
	size_t total = B3_GEOMETRY_BLOB_HEADER;
	for ( int i = first; i < last; ++i )
	{
		total += B3_GEOMETRY_BLOB_ENTRY + (size_t)reg->entries[i].byteCount;
	}
	if ( total > INT32_MAX )
	{
		b3UnlockMutex( store->lock );
		return -1;
	}
	if ( dst != NULL && total <= (size_t)capacity )
	{
		uint8_t* p = dst;
		uint32_t head[3] = { B3_GEOMETRY_BLOB_MAGIC, (uint32_t)first, (uint32_t)( last - first ) };
		memcpy( p, head, sizeof( head ) );
		p += sizeof( head );
		for ( int i = first; i < last; ++i )
		{
			const b3GeometryEntry* e = reg->entries + i;
			uint8_t kind = (uint8_t)e->kind;
			uint32_t byteCount = (uint32_t)e->byteCount;
			*p++ = kind;
			memcpy( p, &byteCount, 4 );
			memcpy( p + 4, &e->contentHash, 8 );
			p += 12;
			memcpy( p, e->bytes, (size_t)e->byteCount );
			p += e->byteCount;
		}
	}
	b3UnlockMutex( store->lock );
	return (int)total;
}

bool b3SnapshotStore_LoadGeometry( b3SnapshotStore* store, const uint8_t* src, int size )
{
	if ( src == NULL || size < B3_GEOMETRY_BLOB_HEADER )
	{
		return false;
	}
	uint32_t head[3];
	memcpy( head, src, sizeof( head ) );
	if ( head[0] != B3_GEOMETRY_BLOB_MAGIC )
	{
		return false;
	}

	// Check the whole blob before touching the store, so a bad one adds nothing.
	const uint8_t* end = src + size;
	const uint8_t* p = src + B3_GEOMETRY_BLOB_HEADER;
	for ( uint32_t i = 0; i < head[2]; ++i )
	{
		if ( end - p < B3_GEOMETRY_BLOB_ENTRY )
		{
			return false;
		}
		uint32_t byteCount;
		memcpy( &byteCount, p + 1, 4 );
		if ( p[0] > (uint8_t)b3_geometryCompound || byteCount > INT32_MAX ||
			 (size_t)( end - p - B3_GEOMETRY_BLOB_ENTRY ) < byteCount )
		{
			return false;
		}
		p += B3_GEOMETRY_BLOB_ENTRY + byteCount;
	}
	if ( p != end )
	{
		return false;
	}

	b3LockMutex( store->lock );
	b3GeometryRegistry* reg = &store->rec->registry;
	bool ok = head[1] <= (uint32_t)reg->count;
	p = src + B3_GEOMETRY_BLOB_HEADER;
	for ( uint32_t i = 0; ok && i < head[2]; ++i )
	{
		uint32_t id = head[1] + i;
		b3GeometryKind kind = (b3GeometryKind)p[0];
		uint32_t byteCount;
		uint64_t contentHash;
		memcpy( &byteCount, p + 1, 4 );
		memcpy( &contentHash, p + 5, 8 );
		const uint8_t* bytes = p + B3_GEOMETRY_BLOB_ENTRY;
		p += B3_GEOMETRY_BLOB_ENTRY + byteCount;
		if ( id < (uint32_t)reg->count )
		{
			// Already held: it must be the same geometry, or the ids disagree.
			const b3GeometryEntry* e = reg->entries + id;
			ok = e->kind == kind && e->byteCount == (int)byteCount && e->contentHash == contentHash &&
				 memcmp( e->bytes, bytes, byteCount ) == 0;
			continue;
		}
		uint8_t* copy = (uint8_t*)b3Alloc( byteCount );
		memcpy( copy, bytes, byteCount );
		b3AppendGeometry( reg, kind, contentHash, copy, (int)byteCount );
	}
	b3UnlockMutex( store->lock );
	return ok;
}

void b3FreeSnapshot( uint8_t* data, int size )
{
	if ( data != NULL )
	{
		b3Free( data, (size_t)size );
	}
}

bool b3World_RestoreSnapshot( b3WorldId worldId, b3SnapshotStore* store, const uint8_t* data, int size )
{
	b3World* world = b3GetWorldFromId( worldId );
	B3_ASSERT( world != NULL && world->locked == false );

	b3SnapshotHeader hdr;
	if ( data == NULL || size < (int)sizeof( hdr ) )
	{
		return false;
	}
	memcpy( &hdr, data, sizeof( hdr ) );
	size_t tables = ( (size_t)hdr.bodyCount + (size_t)hdr.shapeCount + (size_t)hdr.jointCount ) * sizeof( void* );
	if ( hdr.magic != B3_SNAPSHOT_MAGIC || hdr.bodyCount < 0 || hdr.shapeCount < 0 || hdr.jointCount < 0 ||
		 hdr.imageSize < 0 || sizeof( hdr ) + tables + (size_t)hdr.imageSize != (size_t)size )
	{
		return false;
	}
	const uint8_t* userTables = data + sizeof( hdr );
	const uint8_t* image = userTables + tables;

	b3RecReader rdr;
	memset( &rdr, 0, sizeof( rdr ) );
	rdr.data = image;
	rdr.size = hdr.imageSize;
	rdr.replayWorldId = worldId;
	rdr.ok = true;

	b3LockMutex( store->lock );
	b3SyncSlots( store );
	rdr.slots = store->slots;
	rdr.slotCount = store->slotCount;
	bool ok = b3DeserializeIntoShell( image, hdr.imageSize, world, &rdr );
	b3UnlockMutex( store->lock );

	if ( ok == false || world->bodies.count != hdr.bodyCount || world->shapes.count != hdr.shapeCount ||
		 world->joints.count != hdr.jointCount )
	{
		return false;
	}

	const uint8_t* p = userTables;
	for ( int i = 0; i < hdr.bodyCount; ++i, p += sizeof( void* ) )
	{
		memcpy( &world->bodies.data[i].userData, p, sizeof( void* ) );
	}
	for ( int i = 0; i < hdr.shapeCount; ++i, p += sizeof( void* ) )
	{
		memcpy( &world->shapes.data[i].userData, p, sizeof( void* ) );
	}
	for ( int i = 0; i < hdr.jointCount; ++i, p += sizeof( void* ) )
	{
		memcpy( &world->joints.data[i].userData, p, sizeof( void* ) );
	}
	return true;
}
