// SPDX-License-Identifier: MIT
/++
    In-place world snapshots: save the complete simulation state of a world and
    restore it later, into the same world or another one, so stepping resumes
    bit-identically to the original run — the building block for rewind,
    rollback and seekable replays.

    Box3D keeps its world serializer internal (its recording player uses it for
    seek keyframes); these functions are this package's thin public wrapper,
    compiled from `native/box3d_ext/snapshot.c`.
+/
module box3d.snapshot;

import box3d.functions : b3GeometrySet;
import box3d.id : b3WorldId;

/// Shared geometry registry for a family of snapshots. Images reference hull,
/// mesh, height field and compound geometry by id into the store instead of
/// carrying it. Thread safe. A restored world's mesh and height field shapes
/// point into the store, so it must outlive every world restored from it.
struct b3SnapshotStore;

extern (C) nothrow @nogc
{

    /// Create an empty snapshot store.
    b3SnapshotStore* b3CreateSnapshotStore();

    /// Destroy a store. Destroy every world restored from it first.
    void b3DestroySnapshotStore(b3SnapshotStore* store);

    /// Serialize the complete state of an unlocked world (bodies, shapes, contacts
    /// with warm-start impulses, islands, sleep timers, broad-phase trees, id
    /// pools). Body, shape and joint user data ride along as raw pointer values.
    /// Writes the image to `*outData` and returns its size; release it with
    /// `b3FreeSnapshot`.
    int b3World_SaveSnapshot(b3WorldId worldId, b3SnapshotStore* store, ubyte** outData);

    /// As `b3World_SaveSnapshot`, into the caller's buffer: writes the image
    /// straight to `dst` and returns its size. When that is more than `capacity`
    /// nothing past the end of `dst` was written and what it holds is no
    /// image: the caller grows it and saves again. The bytes are those `b3World_SaveSnapshot` returns.
    int b3World_SaveSnapshotInto(b3WorldId worldId, b3SnapshotStore* store, ubyte* dst, int capacity);

    /// Lend the store the geometry in `set`: a saved world's shape that uses
    /// it (the same address) is interned by reference, neither copied nor
    /// hashed. Ids, images and geometry blobs are what they would be without
    /// it. The set must stay until the store is destroyed or given another
    /// (or null), and its geometry until the store and every world restored
    /// from it are destroyed.
    void b3SnapshotStore_SetExternalGeometry(b3SnapshotStore* store, const(b3GeometrySet)* set);

    /// Geometry entries the store holds; an entry, once added, never changes.
    int b3SnapshotStore_GeometryCount(b3SnapshotStore* store);

    /// Write entries `first` up to `last` (exclusive) to `dst` when it holds
    /// `capacity` bytes or more and return the blob size either way; -1 for a
    /// bad range. Loaded into another store (`b3SnapshotStore_LoadGeometry`),
    /// in this process or a later one, the blobs an image was saved through
    /// let that store restore it.
    int b3SnapshotStore_SaveGeometry(b3SnapshotStore* store, int first, int last, ubyte* dst, int capacity);

    /// Add a blob's entries at the ids they had. Entries already held must
    /// match byte for byte. False on a corrupt blob, a mismatch, or a blob
    /// starting past the store's count; a corrupt blob adds nothing.
    bool b3SnapshotStore_LoadGeometry(b3SnapshotStore* store, const(ubyte)* src, int size);

    /// Release an image returned by `b3World_SaveSnapshot`.
    void b3FreeSnapshot(ubyte* data, int size);

    /// Replace the whole simulation state of an unlocked world with an image saved
    /// through the same store. The world keeps its id: ids from the saving world
    /// are valid here once their `world0` names this world. Returns false on a
    /// corrupt or incompatible image.
    bool b3World_RestoreSnapshot(b3WorldId worldId, b3SnapshotStore* store, const(ubyte)* data, int size);
}

version (unittest)
{
    import box3d.collision;
    import box3d.functions;
    import box3d.math_functions;
    import box3d.types;
    import box3d.id;

    // A wave height field under a pile of falling cubes: exercises registry
    // geometry (the field, the shared cube hull), contacts, islands and sleep.
    private struct Scene
    {
        b3WorldId world;
        b3BodyId[] boxes;
        b3HeightFieldData* field;
    }

    private Scene makeScene()
    {
        Scene s;
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = b3Vec3(0, -10, 0);
        s.world = b3CreateWorld(&wd);

        s.field = b3CreateWave(16, 16, b3Vec3(1, 1, 1), 0.4f, 0.3f, false);
        b3BodyDef gd = b3DefaultBodyDef();
        gd.position = b3Vec3(-8, 0, -8);
        const ground = b3CreateBody(s.world, &gd);
        b3ShapeDef gs = b3DefaultShapeDef();
        b3CreateHeightFieldShape(ground, &gs, s.field);

        b3BoxHull cube = b3MakeCubeHull(0.4f);
        foreach (i; 0 .. 24)
        {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3BodyType.b3_dynamicBody;
            bd.position = b3Vec3((i % 4) * 0.9f - 1.5f, 3 + (i / 4) * 0.95f, (i % 3) * 0.3f);
            const b = b3CreateBody(s.world, &bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = 1;
            b3CreateHullShape(b, &sd, &cube.base);
            b3Body_SetUserData(b, cast(void*)(0x1000 + i));
            s.boxes ~= b;
        }
        return s;
    }

    private void destroyScene(ref Scene s)
    {
        b3DestroyWorld(s.world);
        b3DestroyHeightField(s.field);
    }

    // Bit pattern of every box's pose and velocity after each of `steps` steps.
    private uint[] trace(b3WorldId world, const(b3BodyId)[] boxes, int steps)
    {
        uint[] bits;
        foreach (_; 0 .. steps)
        {
            b3World_Step(world, 1.0f / 60.0f, 4);
            foreach (b; boxes)
            {
                const x = b3Body_GetTransform(b);
                const v = b3Body_GetLinearVelocity(b);
                foreach (f; [x.p.x, x.p.y, x.p.z, x.q.v.x, x.q.v.y, x.q.v.z, x.q.s, v.x, v.y, v.z])
                    bits ~= *cast(const(uint)*)&f;
            }
        }
        return bits;
    }

    // `boxes` re-pointed at `world` (same index and generation).
    private b3BodyId[] rebind(const(b3BodyId)[] boxes, b3WorldId world)
    {
        b3BodyId[] r;
        foreach (b; boxes)
            r ~= b3BodyId(b.index1, cast(ushort)(world.index1 - 1), b.generation);
        return r;
    }
}

/// Restoring into the same world after it moved on replays the same steps.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto store = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(store);

    trace(s.world, s.boxes, 45); // Mid-fall: contacts, warm starts, awake islands.
    ubyte* img;
    const size = b3World_SaveSnapshot(s.world, store, &img);
    scope (exit)
        b3FreeSnapshot(img, size);
    const expected = trace(s.world, s.boxes, 120);

    assert(b3World_RestoreSnapshot(s.world, store, img, size));
    assert(trace(s.world, s.boxes, 120) == expected);
}

/// Restoring into a different world reproduces the saving world's steps, and
/// body user data survives.
unittest
{
    auto a = makeScene();
    scope (exit)
        destroyScene(a);
    auto store = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(store);

    trace(a.world, a.boxes, 45);
    ubyte* img;
    const size = b3World_SaveSnapshot(a.world, store, &img);
    scope (exit)
        b3FreeSnapshot(img, size);
    const expected = trace(a.world, a.boxes, 120);

    // An empty world: everything comes from the image.
    b3WorldDef wd = b3DefaultWorldDef();
    const other = b3CreateWorld(&wd);
    scope (exit)
        b3DestroyWorld(other);
    assert(b3World_RestoreSnapshot(other, store, img, size));
    const boxes = rebind(a.boxes, other);
    foreach (i, b; boxes)
        assert(b3Body_GetUserData(b) == cast(void*)(0x1000 + i));
    assert(trace(other, boxes, 120) == expected);
}

/// A corrupt image is refused rather than half-applied.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto store = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(store);
    ubyte* img;
    const size = b3World_SaveSnapshot(s.world, store, &img);
    scope (exit)
        b3FreeSnapshot(img, size);
    assert(!b3World_RestoreSnapshot(s.world, store, img, size - 1));
    img[0] ^= 0xFF;
    assert(!b3World_RestoreSnapshot(s.world, store, img, size));
    img[0] ^= 0xFF;
}

// The image `b3World_SaveSnapshot` makes of `world`, copied to the GC heap.
version (unittest) private ubyte[] saved(b3WorldId world, b3SnapshotStore* store)
{
    ubyte* img;
    const size = b3World_SaveSnapshot(world, store, &img);
    scope (exit)
        b3FreeSnapshot(img, size);
    return img[0 .. size].dup;
}

/// Saving into a caller's buffer gives the same bytes, and a buffer too small
/// is never written past, with the size it needs returned.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto store = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(store);

    trace(s.world, s.boxes, 45);
    const expected = saved(s.world, store);
    auto room = new ubyte[](expected.length);
    foreach (short_; [1, 7, 500, expected.length / 2])
    {
        room[] = 0xAB;
        const cap = expected.length - short_;
        assert(b3World_SaveSnapshotInto(s.world, store, room.ptr, cast(int) cap) == expected.length);
        foreach (b; room[cap .. $])
            assert(b == 0xAB);
    }
    assert(b3World_SaveSnapshotInto(s.world, store, null, 0) == expected.length);
    room = new ubyte[](expected.length + 16);
    assert(b3World_SaveSnapshotInto(s.world, store, room.ptr, cast(int) room.length) == expected.length);
    assert(room[0 .. expected.length] == expected);
}

/// A store that has seen the world's geometry before saves the same bytes as
/// a fresh one, and an image saved into a buffer restores like any other.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto warm = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(warm);

    saved(s.world, warm);
    trace(s.world, s.boxes, 45);
    auto room = new ubyte[](1 << 20);
    const size = b3World_SaveSnapshotInto(s.world, warm, room.ptr, cast(int) room.length);
    assert(size <= room.length);

    auto cold = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(cold);
    assert(room[0 .. size] == saved(s.world, cold));

    const expected = trace(s.world, s.boxes, 120);
    assert(b3World_RestoreSnapshot(s.world, warm, room.ptr, size));
    assert(trace(s.world, s.boxes, 120) == expected);
}

/// Geometry added after the first save is interned on the next one, and the
/// store keeps saving the same bytes as a fresh store.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto warm = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(warm);
    saved(s.world, warm);

    b3BoxHull slab = b3MakeBoxHull(1.5f, 0.2f, 0.7f);
    b3BodyDef bd = b3DefaultBodyDef();
    bd.type = b3BodyType.b3_dynamicBody;
    bd.position = b3Vec3(0, 8, 0);
    const b = b3CreateBody(s.world, &bd);
    b3ShapeDef sd = b3DefaultShapeDef();
    sd.density = 1;
    b3CreateHullShape(b, &sd, &slab.base);
    trace(s.world, s.boxes, 20);

    const again = saved(s.world, warm);
    auto cold = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(cold);
    assert(again == saved(s.world, cold));
}

version (unittest) private ubyte[] geometryBlob(b3SnapshotStore* store, int first, int last)
{
    const size = b3SnapshotStore_SaveGeometry(store, first, last, null, 0);
    assert(size > 0);
    auto blob = new ubyte[](size);
    assert(b3SnapshotStore_SaveGeometry(store, first, last, blob.ptr, size) == size);
    return blob;
}

/// A store loaded with another store's geometry restores that store's images,
/// whether the geometry comes in one blob or in the pieces each save added.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto src = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(src);

    saved(s.world, src);
    const firstCount = b3SnapshotStore_GeometryCount(src);
    assert(firstCount >= 2); // The height field and the cube hull.
    b3BoxHull slab = b3MakeBoxHull(1.5f, 0.2f, 0.7f);
    b3BodyDef bd = b3DefaultBodyDef();
    bd.type = b3BodyType.b3_dynamicBody;
    bd.position = b3Vec3(0, 8, 0);
    const b = b3CreateBody(s.world, &bd);
    b3ShapeDef sd = b3DefaultShapeDef();
    sd.density = 1;
    b3CreateHullShape(b, &sd, &slab.base);
    trace(s.world, s.boxes, 30);
    const img = saved(s.world, src);
    const count = b3SnapshotStore_GeometryCount(src);
    assert(count > firstCount);
    const expected = trace(s.world, s.boxes, 90);

    foreach (pieces; [false, true])
    {
        auto dst = b3CreateSnapshotStore();
        scope (exit)
            b3DestroySnapshotStore(dst);
        if (pieces)
        {
            auto a = geometryBlob(src, 0, firstCount);
            auto c = geometryBlob(src, firstCount, count);
            assert(b3SnapshotStore_LoadGeometry(dst, a.ptr, cast(int) a.length));
            assert(b3SnapshotStore_LoadGeometry(dst, a.ptr, cast(int) a.length), "held entries match");
            assert(b3SnapshotStore_LoadGeometry(dst, c.ptr, cast(int) c.length));
        }
        else
        {
            auto all = geometryBlob(src, 0, count);
            assert(b3SnapshotStore_LoadGeometry(dst, all.ptr, cast(int) all.length));
        }
        assert(b3SnapshotStore_GeometryCount(dst) == count);

        b3WorldDef wd = b3DefaultWorldDef();
        const other = b3CreateWorld(&wd);
        scope (exit)
            b3DestroyWorld(other);
        assert(b3World_RestoreSnapshot(other, dst, img.ptr, cast(int) img.length));
        assert(trace(other, rebind(s.boxes, other), 90) == expected);
        // Saving through the loaded store reuses the loaded ids.
        assert(saved(other, dst) == saved(other, src));
        assert(b3SnapshotStore_GeometryCount(dst) == count);
    }
}

/// A geometry blob that is cut short, out of order or at odds with what the
/// store holds is refused.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto src = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(src);
    saved(s.world, src);
    const count = b3SnapshotStore_GeometryCount(src);
    assert(b3SnapshotStore_SaveGeometry(src, 0, count + 1, null, 0) == -1);

    auto all = geometryBlob(src, 0, count);
    auto tail = geometryBlob(src, 1, count);
    auto dst = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(dst);
    assert(!b3SnapshotStore_LoadGeometry(dst, all.ptr, cast(int) all.length - 1));
    assert(b3SnapshotStore_GeometryCount(dst) == 0, "a corrupt blob adds nothing");
    assert(!b3SnapshotStore_LoadGeometry(dst, tail.ptr, cast(int) tail.length), "entry 0 missing");
    assert(b3SnapshotStore_LoadGeometry(dst, all.ptr, cast(int) all.length));
    auto bad = all.dup;
    bad[$ - 1] ^= 0xFF;
    assert(!b3SnapshotStore_LoadGeometry(dst, bad.ptr, cast(int) bad.length), "held entry differs");
}

/// Lent geometry is interned by reference: the store never holds a copy of
/// the height field, and its image, geometry blob and restores are those of
/// a store that copied it.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    trace(s.world, s.boxes, 45);

    auto copying = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(copying);
    const before = b3GetByteCount();
    const image = saved(s.world, copying);
    const copied = b3GetByteCount() - before;

    auto set = b3CreateGeometrySet();
    scope (exit)
        b3DestroyGeometrySet(set);
    b3GeometrySet_AddHeightField(set, s.field);
    auto lent = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(lent);
    b3SnapshotStore_SetExternalGeometry(lent, set);
    const start = b3GetByteCount();
    assert(saved(s.world, lent) == image);
    assert(copied - (b3GetByteCount() - start) == s.field.byteCount);
    assert(saved(s.world, lent) == image); // From the address seen before.

    static ubyte[] blob(b3SnapshotStore* store)
    {
        const n = b3SnapshotStore_GeometryCount(store);
        auto b = new ubyte[](b3SnapshotStore_SaveGeometry(store, 0, n, null, 0));
        b3SnapshotStore_SaveGeometry(store, 0, n, b.ptr, cast(int) b.length);
        return b;
    }

    assert(blob(lent) == blob(copying));

    const expected = trace(s.world, s.boxes, 120);
    b3WorldDef wd = b3DefaultWorldDef();
    const other = b3CreateWorld(&wd);
    scope (exit)
        b3DestroyWorld(other);
    assert(b3World_RestoreSnapshot(other, lent, image.ptr, cast(int) image.length));
    assert(trace(other, rebind(s.boxes, other), 120) == expected);
}

/// A restored world saves the image it was restored from, byte for byte: what
/// the image leaves out (derived boxes, tree nodes, free slots) comes back as
/// it was. Bodies destroyed, moved by hand and put to sleep leave free slots,
/// enlarged boxes and trees out of their usual order behind.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto store = b3CreateSnapshotStore();
    scope (exit)
        b3DestroySnapshotStore(store);

    b3WorldDef wd = b3DefaultWorldDef();
    const other = b3CreateWorld(&wd);
    scope (exit)
        b3DestroyWorld(other);

    void check()
    {
        const img = saved(s.world, store);
        assert(b3World_RestoreSnapshot(other, store, img.ptr, cast(int) img.length));
        assert(saved(other, store) == img);
        // Bodies name their world's slot, so compare poses, not ids.
        const was = trace(s.world, s.boxes, 20);
        assert(trace(other, rebind(s.boxes, other), 20) == was);
    }

    check();
    trace(s.world, s.boxes, 30);
    foreach (i; [3, 11, 17])
        b3DestroyBody(s.boxes[i]);
    s.boxes = s.boxes[0 .. 3] ~ s.boxes[4 .. 11] ~ s.boxes[12 .. 17] ~ s.boxes[18 .. $];
    check();
    b3Body_SetTransform(s.boxes[0], b3Vec3(5, 6, 5), b3Quat(b3Vec3(0, 0, 0), 1));
    b3Body_SetType(s.boxes[1], b3BodyType.b3_staticBody);
    check();
    trace(s.world, s.boxes, 600);
    check();
}
