// SPDX-License-Identifier: MIT
/++
    Tests for external geometry in recordings: `b3GeometrySet`,
    `b3Recording_SetExternalGeometry` and `b3RecPlayer_CreateWithGeometry`
    (declared in `box3d.functions`).
+/
module box3d.geometryset;

version (unittest)
{
    import box3d.functions;

    // A height field large enough to dominate a recording, under a few
    // falling cubes.
    private struct Scene
    {
        b3WorldId world;
        b3BodyId[] boxes;
        b3HeightFieldData* field;
    }

    private Scene makeScene(float amplitude = 0.4f)
    {
        Scene s;
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = b3Vec3(0, -10, 0);
        s.world = b3CreateWorld(&wd);
        s.field = b3CreateWave(128, 128, b3Vec3(0.25f, 1, 0.25f), amplitude, 0.3f, false);
        b3BodyDef gd = b3DefaultBodyDef();
        gd.position = b3Vec3(-16, 0, -16);
        const ground = b3CreateBody(s.world, &gd);
        b3ShapeDef gs = b3DefaultShapeDef();
        b3CreateHeightFieldShape(ground, &gs, s.field);
        b3BoxHull cube = b3MakeCubeHull(0.4f);
        foreach (i; 0 .. 8)
        {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3BodyType.b3_dynamicBody;
            bd.position = b3Vec3(i * 0.9f - 3.5f, 3, 0);
            const b = b3CreateBody(s.world, &bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = 1;
            b3CreateHullShape(b, &sd, &cube.base);
            s.boxes ~= b;
        }
        return s;
    }

    private void destroyScene(ref Scene s)
    {
        b3DestroyWorld(s.world);
        b3DestroyHeightField(s.field);
    }

    // The world as a recording started and stopped at once: its seed image
    // plus the geometry registry, the form another process can load.
    private ubyte[] seedRecording(b3WorldId world, const(b3GeometrySet)* external)
    {
        auto rec = b3CreateRecording(0);
        scope (exit)
            b3DestroyRecording(rec);
        b3Recording_SetExternalGeometry(rec, external);
        b3World_StartRecording(world, rec);
        b3World_StopRecording(world);
        return b3Recording_GetData(rec)[0 .. b3Recording_GetSize(rec)].dup;
    }

    // Bit pattern of every box's pose after each of `steps` steps.
    private uint[] trace(b3WorldId world, const(b3BodyId)[] boxes, int steps)
    {
        uint[] bits;
        foreach (_; 0 .. steps)
        {
            b3World_Step(world, 1.0f / 60.0f, 4);
            foreach (b; boxes)
            {
                const x = b3Body_GetTransform(b);
                foreach (f; [x.p.x, x.p.y, x.p.z, x.q.v.x, x.q.v.y, x.q.v.z, x.q.s])
                    bits ~= *cast(const(uint)*)&f;
            }
        }
        return bits;
    }

    private b3BodyId[] rebind(const(b3BodyId)[] boxes, b3WorldId world)
    {
        b3BodyId[] r;
        foreach (b; boxes)
            r ~= b3BodyId(b.index1, cast(ushort)(world.index1 - 1), b.generation);
        return r;
    }
}

/// A recording that leaves the height field out is a fraction of the size,
/// and a player given the field steps on exactly as the recorded world does.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    cast(void) trace(s.world, s.boxes, 30); // Mid-fall: contacts and awake bodies.

    auto set = b3CreateGeometrySet();
    scope (exit)
        b3DestroyGeometrySet(set);
    b3GeometrySet_AddHeightField(set, s.field);
    const full = seedRecording(s.world, null);
    const lean = seedRecording(s.world, set);
    assert(lean.length * 4 < full.length);
    const expected = trace(s.world, s.boxes, 90);

    // Built from the same parameters, as a peer would build its own level.
    auto mine = b3CreateWave(128, 128, b3Vec3(0.25f, 1, 0.25f), 0.4f, 0.3f, false);
    scope (exit)
        b3DestroyHeightField(mine);
    auto peerSet = b3CreateGeometrySet();
    b3GeometrySet_AddHeightField(peerSet, mine);
    auto player = b3RecPlayer_CreateWithGeometry(lean.ptr, cast(int) lean.length, 1, peerSet);
    b3DestroyGeometrySet(peerSet); // The player copied what it needed.
    assert(player !is null);
    scope (exit)
        b3RecPlayer_Destroy(player);
    const w = b3RecPlayer_GetWorldId(player);
    assert(trace(w, rebind(s.boxes, w), 90) == expected);
}

/// Without the geometry a recording names, or with different geometry, the
/// player refuses it; a recording that carries everything needs no set.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto set = b3CreateGeometrySet();
    scope (exit)
        b3DestroyGeometrySet(set);
    b3GeometrySet_AddHeightField(set, s.field);
    const lean = seedRecording(s.world, set);
    assert(b3RecPlayer_Create(lean.ptr, cast(int) lean.length, 1) is null);

    auto other = b3CreateWave(128, 128, b3Vec3(0.25f, 1, 0.25f), 0.5f, 0.3f, false);
    scope (exit)
        b3DestroyHeightField(other);
    auto otherSet = b3CreateGeometrySet();
    scope (exit)
        b3DestroyGeometrySet(otherSet);
    b3GeometrySet_AddHeightField(otherSet, other);
    assert(b3RecPlayer_CreateWithGeometry(lean.ptr, cast(int) lean.length, 1, otherSet) is null);

    const full = seedRecording(s.world, null);
    auto player = b3RecPlayer_CreateWithGeometry(full.ptr, cast(int) full.length, 1, otherSet);
    assert(player !is null);
    b3RecPlayer_Destroy(player);
}

/// Geometry in the set that the world does not use changes nothing.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto unused = b3CreateWave(16, 16, b3Vec3(1, 1, 1), 0.2f, 0.3f, false);
    scope (exit)
        b3DestroyHeightField(unused);
    auto set = b3CreateGeometrySet();
    scope (exit)
        b3DestroyGeometrySet(set);
    b3GeometrySet_AddHeightField(set, unused);
    b3GeometrySet_AddHeightField(set, unused);
    assert(seedRecording(s.world, set) == seedRecording(s.world, null));
}

/// Geometry in the set that a world shape uses itself is recorded without a
/// copy of it.
unittest
{
    auto s = makeScene();
    scope (exit)
        destroyScene(s);
    auto set = b3CreateGeometrySet();
    scope (exit)
        b3DestroyGeometrySet(set);
    b3GeometrySet_AddHeightField(set, s.field);
    auto rec = b3CreateRecording(1 << 20);
    scope (exit)
        b3DestroyRecording(rec);
    b3Recording_SetExternalGeometry(rec, set);
    const before = b3GetByteCount();
    b3World_StartRecording(s.world, rec);
    b3World_StopRecording(s.world);
    assert(b3GetByteCount() - before < s.field.byteCount);
}
