// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using System.Reflection;
using Box2D.NET.Shared;
using NUnit.Framework;
using static Box2D.NET.B2AABBs;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2Distances;
using static Box2D.NET.B2DistanceJoints;
using static Box2D.NET.B2Geometries;
using static Box2D.NET.B2Ids;
using static Box2D.NET.B2Joints;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2MotionLockJoints;
using static Box2D.NET.B2MotorJoints;
using static Box2D.NET.B2PrismaticJoints;
using static Box2D.NET.B2Recordings;
using static Box2D.NET.B2Replays;
using static Box2D.NET.B2RevoluteJoints;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2Snapshots;
using static Box2D.NET.B2Types;
using static Box2D.NET.B2WeldJoints;
using static Box2D.NET.B2WheelJoints;
using static Box2D.NET.B2Worlds;
using static Box2D.NET.Shared.Benchmarks;

namespace Box2D.NET.Test;

// Port of upstream test_snapshot.c
public class B2SnapshotTest
{
    private static readonly string s_snapPath = Path.Combine(Path.GetTempPath(), "b2_test_snapshot_midstream.b2rec");

    // Ids held across a snapshot to prove they keep resolving after an in-place restore
    private struct SnapshotIds
    {
        public B2BodyId body;
        public B2ShapeId shape;
        public B2JointId joint;
        public B2ChainId chain;
    }

    // Build a scene that exercises every heap-bearing container:
    // - ground (static box)
    // - main stack of dynamic boxes (settling stack)
    // - several joint types (revolute, prismatic, distance, weld)
    // - one chain shape
    // - one sensor shape overlapping a moving body
    // - isolated second stack let to sleep before the snapshot
    //
    // Returns the worldId. outIds holds one id of each kind
    // (body, shape, joint, chain) so a caller can check they survive an in-place restore.
    private static B2WorldId BuildScene(int workerCount, out SnapshotIds outIds)
    {
        B2JointId heldJoint = b2_nullJointId;
        B2ChainId heldChain = b2_nullChainId;

        B2WorldDef def = b2DefaultWorldDef();
        def.workerCount = workerCount;
        B2WorldId worldId = b2CreateWorld(def);

        // Ground
        {
            B2BodyDef bd = b2DefaultBodyDef();
            bd.position = new B2Pos(0.0f, -1.0f);
            B2BodyId groundId = b2CreateBody(worldId, bd);

            B2Polygon groundBox = b2MakeBox(40.0f, 1.0f);
            B2ShapeDef sd = b2DefaultShapeDef();
            b2CreatePolygonShape(groundId, sd, groundBox);
        }

        // Main stack: 8 dynamic boxes
        B2BodyId stackTop = b2_nullBodyId;
        {
            B2ShapeDef sd = b2DefaultShapeDef();
            B2Polygon box = b2MakeBox(0.5f, 0.5f);
            for (int i = 0; i < 8; ++i)
            {
                B2BodyDef bd = b2DefaultBodyDef();
                bd.type = B2BodyType.b2_dynamicBody;
                bd.position = new B2Pos(0.0f, 0.5f + (float)i * 1.1f);
                B2BodyId bodyId = b2CreateBody(worldId, bd);
                b2CreatePolygonShape(bodyId, sd, box);
                stackTop = bodyId;
            }
        }

        // Joint bodies: two dynamic bodies, one for each pair of joints
        B2BodyDef jbDef = b2DefaultBodyDef();
        jbDef.type = B2BodyType.b2_dynamicBody;
        jbDef.position = new B2Pos(5.0f, 2.0f);
        B2BodyId jbA = b2CreateBody(worldId, jbDef);
        jbDef.position = new B2Pos(7.0f, 2.0f);
        B2BodyId jbB = b2CreateBody(worldId, jbDef);
        jbDef.position = new B2Pos(9.0f, 2.0f);
        B2BodyId jbC = b2CreateBody(worldId, jbDef);
        jbDef.position = new B2Pos(11.0f, 2.0f);
        B2BodyId jbD = b2CreateBody(worldId, jbDef);

        B2Polygon jbox = b2MakeBox(0.3f, 0.3f);
        B2ShapeDef jsd = b2DefaultShapeDef();
        B2ShapeId heldShape = b2CreatePolygonShape(jbA, jsd, jbox);
        b2CreatePolygonShape(jbB, jsd, jbox);
        b2CreatePolygonShape(jbC, jsd, jbox);
        b2CreatePolygonShape(jbD, jsd, jbox);

        // Revolute joint (mirrors determinism.c idiom)
        {
            B2RevoluteJointDef rd = b2DefaultRevoluteJointDef();
            rd.enableLimit = true;
            rd.lowerAngle = -0.1f * B2_PI;
            rd.upperAngle = 0.2f * B2_PI;
            rd.enableSpring = true;
            rd.hertz = 1.0f;
            rd.dampingRatio = 1.0f;
            rd.enableMotor = true;
            rd.maxMotorTorque = 0.5f;
            rd.@base.bodyIdA = jbA;
            rd.@base.bodyIdB = jbB;
            rd.@base.localFrameA.p = new Vector2(0.3f, 0.0f);
            rd.@base.localFrameB.p = new Vector2(-0.3f, 0.0f);
            heldJoint = b2CreateRevoluteJoint(worldId, rd);
        }

        // Prismatic joint
        {
            B2PrismaticJointDef pd = b2DefaultPrismaticJointDef();
            pd.enableLimit = true;
            pd.lowerTranslation = -0.5f;
            pd.upperTranslation = 0.5f;
            pd.@base.bodyIdA = jbB;
            pd.@base.bodyIdB = jbC;
            pd.@base.localFrameA.p = new Vector2(0.3f, 0.0f);
            pd.@base.localFrameB.p = new Vector2(-0.3f, 0.0f);
            b2CreatePrismaticJoint(worldId, pd);
        }

        // Distance joint
        {
            B2DistanceJointDef dd = b2DefaultDistanceJointDef();
            dd.length = 2.0f;
            dd.@base.bodyIdA = jbC;
            dd.@base.bodyIdB = jbD;
            dd.@base.localFrameA.p = new Vector2(0.3f, 0.0f);
            dd.@base.localFrameB.p = new Vector2(-0.3f, 0.0f);
            b2CreateDistanceJoint(worldId, dd);
        }

        // Weld joint
        {
            B2WeldJointDef wd = b2DefaultWeldJointDef();
            wd.linearHertz = 5.0f;
            wd.linearDampingRatio = 0.7f;
            wd.@base.bodyIdA = jbD;
            wd.@base.bodyIdB = stackTop;
            wd.@base.localFrameA.p = new Vector2(0.3f, 0.0f);
            wd.@base.localFrameB.p = new Vector2(0.0f, 0.0f);
            b2CreateWeldJoint(worldId, wd);
        }

        // Chain shape on a static body
        {
            B2BodyDef cbd = b2DefaultBodyDef();
            cbd.position = new B2Pos(-10.0f, 0.0f);
            B2BodyId chainBodyId = b2CreateBody(worldId, cbd);

            Vector2[] chainPoints = { new Vector2(-2.0f, 0.0f), new Vector2(0.0f, 0.0f), new Vector2(2.0f, 0.0f) };
            B2SurfaceMaterial chainMat = b2DefaultSurfaceMaterial();
            chainMat.friction = 0.4f;
            B2ChainDef chainDef = b2DefaultChainDef();
            chainDef.points = chainPoints;
            chainDef.pointCount = 3;
            chainDef.ghost1 = new Vector2(-4.0f, 0.0f);
            chainDef.ghost2 = new Vector2(4.0f, 2.0f);
            chainDef.materials = new[] { chainMat };
            chainDef.materialCount = 1;
            chainDef.isLoop = false;
            heldChain = b2CreateChain(chainBodyId, chainDef);
        }

        // Sensor on a static body, overlapping the scene area
        {
            B2BodyDef sbd = b2DefaultBodyDef();
            sbd.position = new B2Pos(0.0f, 5.0f);
            B2BodyId sensorBodyId = b2CreateBody(worldId, sbd);

            B2Polygon sensorBox = b2MakeBox(3.0f, 3.0f);
            B2ShapeDef sensorDef = b2DefaultShapeDef();
            sensorDef.isSensor = true;
            sensorDef.enableSensorEvents = true;
            b2CreatePolygonShape(sensorBodyId, sensorDef, sensorBox);
        }

        // Isolated second stack far from the main scene — will go to sleep independently
        {
            B2ShapeDef sd = b2DefaultShapeDef();
            B2Polygon box = b2MakeBox(0.5f, 0.5f);
            for (int i = 0; i < 6; ++i)
            {
                B2BodyDef bd = b2DefaultBodyDef();
                bd.type = B2BodyType.b2_dynamicBody;
                bd.position = new B2Pos(40.0f, 0.5f + (float)i * 1.1f);
                B2BodyId bodyId = b2CreateBody(worldId, bd);
                b2CreatePolygonShape(bodyId, sd, box);
            }
        }

        // A destroyed static shape leaves a free pair in the static tree. Nothing rebuilds the
        // static tree on its own, so the hole is still there at every snapshot below.
        {
            B2BodyDef bd = b2DefaultBodyDef();
            bd.position = new B2Pos(-30.0f, 10.0f);
            B2BodyId scrapId = b2CreateBody(worldId, bd);

            B2Polygon scrapBox = b2MakeBox(0.5f, 0.5f);
            B2ShapeDef sd = b2DefaultShapeDef();
            b2CreatePolygonShape(scrapId, sd, scrapBox);
            b2DestroyBody(scrapId);
        }

        outIds.body = stackTop;
        outIds.shape = heldShape;
        outIds.joint = heldJoint;
        outIds.chain = heldChain;

        return worldId;
    }

    // Step until both the main scene and the isolated stack have settled to sleep.
    // Returns the step count used. Mirrors the settle-detect idiom from determinism.c.
    private static int StepUntilSleep(B2WorldId worldId)
    {
        float dt = 1.0f / 60.0f;
        int subSteps = 4;
        int maxSteps = 500;

        for (int step = 0; step < maxSteps; ++step)
        {
            b2World_Step(worldId, dt, subSteps);

            int awake = b2World_GetAwakeBodyCount(worldId);
            if (awake == 0)
            {
                return step + 1;
            }
        }
        return maxSteps;
    }

    [Test]
    public void SnapshotTest()
    {
        // Phase 1: build and settle worldA
        B2WorldId worldAId = BuildScene(1, out _);
        StepUntilSleep(worldAId);

        B2World worldA = b2GetWorldFromId(worldAId);

        // The sleeping-set path (sets beyond the initial 3) must be exercised
        Assert.That(worldA.solverSets.count > 3);

        // The free pair image only round trips if a tree actually has a hole
        Assert.That(worldA.broadPhase.trees[(int)B2BodyType.b2_staticBody].pairFreeList != B2_NULL_INDEX);

        // Serialize worldA
        B2RecBuffer buf = new B2RecBuffer();
        b2SerializeWorld(worldA, ref buf);
        Assert.That(buf.size > 0);

        // Phase 2: deserialize into worldB (same worker count)
        B2WorldId worldBId = b2CreateWorldFromSnapshot(buf.data, buf.size, 1);
        Assert.That(b2World_IsValid(worldBId));

        B2World worldB = b2GetWorldFromId(worldBId);

        // Immediate hash check — A and B must be identical
        ulong hashA0 = b2HashWorldState(worldA);
        ulong hashB0 = b2HashWorldState(worldB);
        Assert.That(hashA0 == hashB0);

        ulong deepA0 = b2HashWorldStateDeep(worldA);
        ulong deepB0 = b2HashWorldStateDeep(worldB);
        Assert.That(deepA0 == deepB0);

        // Free pairs are chained through the parent index of their first node, so a broken
        // restore shows up here and not in the hashes, which never read tree nodes
        for (int treeType = 0; treeType < (int)B2BodyType.b2_bodyTypeCount; ++treeType)
        {
            ref B2DynamicTree treeA = ref worldA.broadPhase.trees[treeType];
            ref B2DynamicTree treeB = ref worldB.broadPhase.trees[treeType];
            Assert.That(treeA.nodeEnd == treeB.nodeEnd);
            Assert.That(treeA.pairFreeList == treeB.pairFreeList);

            for (int pair = treeA.pairFreeList; pair != B2_NULL_INDEX; pair = treeA.parents[pair])
            {
                Assert.That(treeA.parents[pair] == treeB.parents[pair]);
                Assert.That(treeA.parents[pair + 1] == treeB.parents[pair + 1]);
            }
        }

        // Phase 3: lockstep worldA vs worldB for 120 steps, assert both hashes match each step
        float dt = 1.0f / 60.0f;
        int subSteps = 4;
        for (int step = 0; step < 120; ++step)
        {
            b2World_Step(worldAId, dt, subSteps);
            b2World_Step(worldBId, dt, subSteps);

            ulong sA = b2HashWorldState(worldA);
            ulong sB = b2HashWorldState(worldB);
            Assert.That(sA == sB, $"shallow hash mismatch at lockstep step {step} (A={sA} B={sB})");

            ulong dA = b2HashWorldStateDeep(worldA);
            ulong dB = b2HashWorldStateDeep(worldB);
            Assert.That(dA == dB, $"deep hash mismatch at lockstep step {step} (A={dA} B={dB})");
        }

        // Phase 4: restore is worker-count independent. Snapshot worldA at its current state,
        // rebuild it at one and four workers from the same bytes, then lockstep the two.
        buf = new B2RecBuffer();
        b2SerializeWorld(worldA, ref buf);

        B2WorldId worldA1Id = b2CreateWorldFromSnapshot(buf.data, buf.size, 1);
        Assert.That(b2World_IsValid(worldA1Id));
        B2World worldA1 = b2GetWorldFromId(worldA1Id);

        B2WorldId worldCId = b2CreateWorldFromSnapshot(buf.data, buf.size, 4);
        Assert.That(b2World_IsValid(worldCId));
        B2World worldC = b2GetWorldFromId(worldCId);

        Assert.That(b2HashWorldState(worldA1) == b2HashWorldState(worldC));

        for (int step = 0; step < 120; ++step)
        {
            b2World_Step(worldA1Id, dt, subSteps);
            b2World_Step(worldCId, dt, subSteps);

            ulong sA1 = b2HashWorldState(worldA1);
            ulong sC = b2HashWorldState(worldC);
            Assert.That(sA1 == sC, $"one vs four worker hash mismatch at step {step} (1w={sA1} 4w={sC})");
        }

        // Phase 5: in-place restore keeps held ids working and rolls the world back exactly
        B2WorldId rId = BuildScene(1, out SnapshotIds ids);
        StepUntilSleep(rId);
        B2World rWorld = b2GetWorldFromId(rId);

        // Producer: size query, then fill a caller-owned buffer
        int imageSize = b2World_GetSnapshot(rId, null, 0);
        Assert.That(imageSize > 0);
        byte[] image = new byte[imageSize];
        int written = b2World_GetSnapshot(rId, image, imageSize);
        Assert.That(written == imageSize);

        ulong snapHash = b2HashWorldStateDeep(rWorld);

        // Diverge from the snapshot: push a held body and add a body that did not exist at the snapshot
        b2Body_SetLinearVelocity(ids.body, new Vector2(3.0f, 6.0f));
        b2Body_SetAwake(ids.body, true);
        B2BodyDef postDef = b2DefaultBodyDef();
        postDef.type = B2BodyType.b2_dynamicBody;
        postDef.position = new B2Pos(20.0f, 20.0f);
        B2BodyId postBody = b2CreateBody(rId, postDef);
        for (int step = 0; step < 30; ++step)
        {
            b2World_Step(rId, dt, subSteps);
        }
        Assert.That(b2HashWorldStateDeep(rWorld) != snapHash);

        Assert.That(b2World_RestoreFromSnapshot(rId, image, imageSize));

        // Whole-world state rolled back to the snapshot instant
        Assert.That(b2HashWorldStateDeep(rWorld) == snapHash);

        // The world id and every id held at the snapshot instant resolve again
        Assert.That(b2World_IsValid(rId));
        Assert.That(b2Body_IsValid(ids.body));
        Assert.That(b2Shape_IsValid(ids.shape));
        Assert.That(b2Joint_IsValid(ids.joint));
        Assert.That(b2Chain_IsValid(ids.chain));

        // An id minted after the snapshot is rejected, not aliased onto a different object
        Assert.That(b2Body_IsValid(postBody) == false);

        // Phase 6: a rejected image leaves the world untouched
        ulong preBadHash = b2HashWorldStateDeep(rWorld);
        Assert.That(b2World_RestoreFromSnapshot(rId, null, 0) == false);
        byte[] corrupt = new byte[imageSize];
        Array.Copy(image, corrupt, imageSize);
        corrupt[0] ^= 0xFF; // break the magic
        Assert.That(b2World_RestoreFromSnapshot(rId, corrupt, imageSize) == false);
        Assert.That(b2HashWorldStateDeep(rWorld) == preBadHash);

        // The node capacity in the image is only an allocation hint. A huge one must not drive the
        // allocation, the live nodes bound it. Find the static tree record by the fields that survive
        // a restore exactly, the capacity itself may have been clamped.
        ref B2DynamicTree staticTree = ref rWorld.broadPhase.trees[(int)B2BodyType.b2_staticBody];
        byte[] treeHead = BitConverter.GetBytes(staticTree.nodeEnd);
        int[] treeFields = { staticTree.pairFreeList, staticTree.proxyCount, staticTree.proxyCapacity, staticTree.proxyFreeList, staticTree.dfsOrdered ? 1 : 0 };
        byte[] treeTail = new byte[20];
        Buffer.BlockCopy(treeFields, 0, treeTail, 0, treeTail.Length);
        int treeOffset = -1;
        for (int i = 0; i + 28 <= imageSize; ++i)
        {
            if (image.AsSpan(i, 4).SequenceEqual(treeHead) && image.AsSpan(i + 8, 20).SequenceEqual(treeTail))
            {
                treeOffset = i;
                break;
            }
        }
        Assert.That(treeOffset >= 0);

        byte[] greedy = new byte[imageSize];
        Array.Copy(image, greedy, imageSize);
        int hugeCapacity = int.MaxValue / 64;
        BitConverter.GetBytes(hugeCapacity).CopyTo(greedy, treeOffset + 4);
        Assert.That(b2World_RestoreFromSnapshot(rId, greedy, imageSize));
        Assert.That(b2HashWorldStateDeep(rWorld) == snapHash);
        Assert.That(staticTree.nodeCapacity <= 2 * staticTree.nodeEnd);

        // Repeated in-place restore over the chain/sensor/island heap must not leak
        for (int i = 0; i < 3; ++i)
        {
            Assert.That(b2World_RestoreFromSnapshot(rId, image, imageSize));
        }
        Assert.That(b2HashWorldStateDeep(rWorld) == snapHash);

        // Phase 7: restore is worker-count independent. Restore the one-worker image into a
        // four-worker world and lockstep it against the same image loaded fresh at one worker.
        B2WorldDef def4 = b2DefaultWorldDef();
        def4.workerCount = 4;
        B2WorldId sId = b2CreateWorld(def4);
        Assert.That(b2World_RestoreFromSnapshot(sId, image, imageSize));
        B2World sWorld = b2GetWorldFromId(sId);

        B2WorldId freshId = b2CreateWorldFromSnapshot(image, imageSize, 1);
        Assert.That(b2World_IsValid(freshId));
        B2World freshWorld = b2GetWorldFromId(freshId);

        Assert.That(b2HashWorldState(sWorld) == b2HashWorldState(freshWorld));
        for (int step = 0; step < 120; ++step)
        {
            b2World_Step(sId, dt, subSteps);
            b2World_Step(freshId, dt, subSteps);
            Assert.That(b2HashWorldState(sWorld) == b2HashWorldState(freshWorld), $"in-place vs fresh hash mismatch at step {step}");
        }

        // Phase 8: mid-stream recording into a file, then deterministic replay. b2World_StartRecording
        // writes a snapshot of the live world, the file then continues with the hook log. Replay passing
        // proves the deserialized snapshot reproduced the live world for every recorded step.
        {
            B2WorldId wId = BuildScene(1, out _);

            // Snapshot mid-motion so the recorded tail exercises moving bodies, not a settled world
            for (int step = 0; step < 20; ++step)
            {
                b2World_Step(wId, dt, subSteps);
            }

            B2Recording rec = b2CreateRecording(0);
            b2World_StartRecording(wId, rec);
            for (int step = 0; step < 60; ++step)
            {
                b2World_Step(wId, dt, subSteps);
            }
            b2World_StopRecording(wId);
            b2DestroyWorld(wId);

            byte[] recData = b2Recording_GetData(rec);
            int recSize = b2Recording_GetSize(rec);
            Assert.That(b2ValidateRecording(recData, recSize, 0));
            Assert.That(b2ValidateRecording(recData, recSize, 4));

            // File round-trip: save the buffer, load it back, and replay the loaded copy
            Assert.That(b2Recording_SaveToFile(rec, s_snapPath));
            B2Recording loaded = b2CreateRecordingFromFile(s_snapPath);
            Assert.That(loaded != null);
            Assert.That(b2ValidateRecording(b2Recording_GetData(loaded), b2Recording_GetSize(loaded), 0));
            b2DestroyRecording(loaded);

            // The player opens the recording and the replay world id is stable across a restart
            B2Replay player = b2CreateReplay(recData, recSize, 0);
            Assert.That(player != null);
            B2WorldId pid0 = b2Replay_GetWorldId(player);

            int frames = 0;
            while (b2Replay_StepFrame(player))
            {
                frames += 1;
            }
            Assert.That(frames == 60);
            Assert.That(b2Replay_HasDiverged(player) == false);

            b2Replay_Restart(player);
            B2WorldId pid1 = b2Replay_GetWorldId(player);
            Assert.That(pid0.index1 == pid1.index1 && pid0.generation == pid1.generation);
            Assert.That(b2Replay_GetFrame(player) == 0);

            int frames2 = 0;
            while (b2Replay_StepFrame(player))
            {
                frames2 += 1;
            }
            Assert.That(frames2 == 60);
            Assert.That(b2Replay_HasDiverged(player) == false);

            b2DestroyReplay(player);
            b2DestroyRecording(rec);
        }

        // Phase 9: snapshot-equals-real. A world built from a mid-stream snapshot must reproduce the
        // origin world's future step for step, not merely be internally self-consistent.
        {
            B2WorldId wId = BuildScene(1, out _);

            // Snapshot mid-motion so the compared tail has real dynamics
            for (int step = 0; step < 20; ++step)
            {
                b2World_Step(wId, dt, subSteps);
            }

            int snapSize = b2World_GetSnapshot(wId, null, 0);
            byte[] snap = new byte[snapSize];
            b2World_GetSnapshot(wId, snap, snapSize);

            B2World origin = b2GetWorldFromId(wId);

            const int tailSteps = 90;
            ulong[] realTail = new ulong[tailSteps];
            for (int step = 0; step < tailSteps; ++step)
            {
                b2World_Step(wId, dt, subSteps);
                realTail[step] = b2HashWorldState(origin);
            }

            B2WorldId cId = b2CreateWorldFromSnapshot(snap, snapSize, 1);
            Assert.That(b2World_IsValid(cId));
            B2World clone = b2GetWorldFromId(cId);
            for (int step = 0; step < tailSteps; ++step)
            {
                b2World_Step(cId, dt, subSteps);
                Assert.That(realTail[step] == b2HashWorldState(clone), $"snapshot-equals-real mismatch at tail step {step}");
            }

            b2DestroyWorld(wId);
            b2DestroyWorld(cId);
        }

        // Phase 10: a recording started before the first step also restarts in place, with a stable
        // replay world id
        {
            B2WorldDef wd = b2DefaultWorldDef();
            wd.workerCount = 1;
            B2WorldId wId = b2CreateWorld(wd);

            B2Recording rec = b2CreateRecording(0);
            b2World_StartRecording(wId, rec);

            B2BodyDef bd = b2DefaultBodyDef();
            bd.type = B2BodyType.b2_dynamicBody;
            bd.position = new B2Pos(0.0f, 8.0f);
            B2BodyId fallingBody = b2CreateBody(wId, bd);
            B2Polygon box = b2MakeBox(0.5f, 0.5f);
            B2ShapeDef sdef = b2DefaultShapeDef();
            b2CreatePolygonShape(fallingBody, sdef, box);

            for (int step = 0; step < 30; ++step)
            {
                b2World_Step(wId, dt, subSteps);
            }
            b2World_StopRecording(wId);
            b2DestroyWorld(wId);

            B2Replay player = b2CreateReplay(b2Recording_GetData(rec), b2Recording_GetSize(rec), 0);
            Assert.That(player != null);
            B2WorldId pid0 = b2Replay_GetWorldId(player);
            for (int i = 0; i < 5; ++i)
            {
                b2Replay_StepFrame(player);
            }
            b2Replay_Restart(player);
            B2WorldId pid1 = b2Replay_GetWorldId(player);
            Assert.That(pid0.index1 == pid1.index1 && pid0.generation == pid1.generation);
            Assert.That(b2Replay_GetFrame(player) == 0);
            b2DestroyReplay(player);
            b2DestroyRecording(rec);
        }

        // Phase 11: restore clears the event buffers. End events queued by a between-step mutator
        // must not survive a rollback and surface after the first resimmed step.
        {
            B2WorldDef wd = b2DefaultWorldDef();
            wd.workerCount = 1;
            B2WorldId wId = b2CreateWorld(wd);
            B2World w = b2GetWorldFromId(wId);

            B2BodyDef gbd = b2DefaultBodyDef();
            gbd.position = new B2Pos(0.0f, -1.0f);
            B2BodyId ground = b2CreateBody(wId, gbd);
            B2Polygon groundBox = b2MakeBox(10.0f, 1.0f);
            B2ShapeDef gsd = b2DefaultShapeDef();
            gsd.enableContactEvents = true;
            b2CreatePolygonShape(ground, gsd, groundBox);

            B2BodyDef bd = b2DefaultBodyDef();
            bd.type = B2BodyType.b2_dynamicBody;
            bd.position = new B2Pos(0.0f, 0.5f);
            B2BodyId box = b2CreateBody(wId, bd);
            B2Polygon boxPoly = b2MakeBox(0.5f, 0.5f);
            B2ShapeDef bsd = b2DefaultShapeDef();
            bsd.enableContactEvents = true;
            b2CreatePolygonShape(box, bsd, boxPoly);

            // Settle so the box rests on the ground with a live touching contact
            for (int step = 0; step < 60; ++step)
            {
                b2World_Step(wId, dt, subSteps);
            }

            // The public state hash accessor must match the internal deep hash
            Assert.That(b2World_GetStateHash(wId) == b2HashWorldStateDeep(w));

            int snapSize = b2World_GetSnapshot(wId, null, 0);
            byte[] snap = new byte[snapSize];
            b2World_GetSnapshot(wId, snap, snapSize);

            // Disabling the resting box destroys its touching contact and queues an end event,
            // exactly the between-step mutation a rollback would discard
            b2Body_Disable(box);
            Assert.That(w.contactEndEvents[w.endEventArrayIndex].count >= 1);

            Assert.That(b2World_RestoreFromSnapshot(wId, snap, snapSize));

            // Restore must leave no queued end events in either half of the double buffer
            Assert.That(w.contactEndEvents[0].count == 0);
            Assert.That(w.contactEndEvents[1].count == 0);

            // The resimmed step keeps the box resting, so no end event should reach the user
            b2World_Step(wId, dt, subSteps);
            B2ContactEvents events = b2World_GetContactEvents(wId);
            Assert.That(events.endCount == 0);

            b2DestroyWorld(wId);
        }

        File.Delete(s_snapPath);

        // Clean up
        b2DestroyWorld(worldAId);
        b2DestroyWorld(worldBId);
        b2DestroyWorld(worldA1Id);
        b2DestroyWorld(worldCId);
        b2DestroyWorld(rId);
        b2DestroyWorld(sId);
        b2DestroyWorld(freshId);
    }

    // Not upstream. Truncated or damaged images must be turned away without throwing, and a failed
    // in-place restore must leave a world that can still be destroyed.
    [Test]
    public void DamagedSnapshotTest()
    {
        B2WorldId worldId = BuildScene(1, out _);
        for (int step = 0; step < 20; ++step)
        {
            b2World_Step(worldId, 1.0f / 60.0f, 4);
        }

        int size = b2World_GetSnapshot(worldId, null, 0);
        byte[] image = new byte[size];
        Assert.That(b2World_GetSnapshot(worldId, image, size), Is.EqualTo(size));

        // A buffer that is too small gets the needed size and no bytes
        byte[] small = new byte[size - 1];
        Assert.That(b2World_GetSnapshot(worldId, small, size - 1), Is.EqualTo(size));
        Assert.That(small, Is.All.Zero);

        for (int length = 0; length < size; length += 1 + size / 211)
        {
            B2WorldId partial = b2CreateWorldFromSnapshot(image, length, 1);
            Assert.That(b2World_IsValid(partial), Is.False, $"accepted {length} of {size} bytes");
        }

        // Random damage may go unnoticed in a float, so only the absence of an exception is checked
        Random random = new Random(42);
        for (int i = 0; i < 400; ++i)
        {
            byte[] damaged = (byte[])image.Clone();
            int offset = random.Next(0, size - 4);
            BitConverter.GetBytes(i % 2 == 0 ? int.MaxValue : random.Next()).CopyTo(damaged, offset);
            B2WorldId damagedId = b2CreateWorldFromSnapshot(damaged, size, 1);
            if (b2World_IsValid(damagedId))
            {
                b2DestroyWorld(damagedId);
            }
        }

        b2DestroyWorld(worldId);
    }

    // Not upstream. The hashes cover the simulation state only, so walk both object graphs and compare
    // every field. Catches a field that was added to a type but forgotten in the snapshot.
    [Test]
    public void SnapshotFieldTest()
    {
        B2WorldId idA = BuildScene(1, out _);
        for (int step = 0; step < 90; ++step)
        {
            b2World_Step(idA, 1.0f / 60.0f, 4);
        }

        int size = b2World_GetSnapshot(idA, null, 0);
        byte[] image = new byte[size];
        b2World_GetSnapshot(idA, image, size);
        B2WorldId idB = b2CreateWorldFromSnapshot(image, size, 1);
        Assert.That(b2World_IsValid(idB));

        List<string> differences = new List<string>();
        CompareValues("world", b2GetWorldFromId(idA), b2GetWorldFromId(idB), new HashSet<object>(ReferenceEqualityComparer.Instance), differences);
        Assert.That(differences, Is.Empty, string.Join("\n", differences));

        b2DestroyWorld(idA);
        b2DestroyWorld(idB);
    }

    // Scratch data that every step rebuilds, plus host settings and events that a restore resets on purpose
    private static readonly string[] s_transientFields =
    {
        "world.worldId", "world.generation", "world.profile", "world.stepContext", "world.taskContexts", "world.sensorTaskContexts",
        "world.bodyMoveEvents", "world.broadPhase.crossSeeds", "world.crossContext", "world.graphColorBlocks",
        ".wideConstraintStart", ".wideConstraintCount", ".overflowConstraints",
        ".nodeCapacity", ".swapNodes", ".leafIndices", ".leafNodes", ".leafCenters", ".rebuildCapacity",
    };

    private static void CompareValues(string path, object a, object b, HashSet<object> visited, List<string> differences)
    {
        foreach (string field in s_transientFields)
        {
            if (path.EndsWith(field))
            {
                return;
            }
        }

        if (a == null || b == null)
        {
            if (a != b)
            {
                differences.Add($"{path}: {a ?? "null"} vs {b ?? "null"}");
            }

            return;
        }

        Type type = a.GetType();
        if (type.IsPrimitive || type.IsEnum || type == typeof(string))
        {
            if (a.Equals(b) == false)
            {
                differences.Add($"{path}: {a} vs {b}");
            }

            return;
        }

        if (typeof(Delegate).IsAssignableFrom(type) || type.Namespace.StartsWith("System.Threading"))
        {
            return;
        }

        if (type.IsValueType == false && visited.Add(a) == false)
        {
            return;
        }

        if (type.IsArray)
        {
            Array arrayA = (Array)a;
            Array arrayB = (Array)b;
            for (int i = 0; i < Math.Min(arrayA.Length, arrayB.Length); ++i)
            {
                CompareValues($"{path}[{i}]", arrayA.GetValue(i), arrayB.GetValue(i), visited, differences);
            }

            return;
        }

        if (type.IsGenericType && type.GetGenericTypeDefinition() == typeof(B2Array<>))
        {
            // Only the live elements are part of the state
            int countA = (int)type.GetField("count").GetValue(a);
            int countB = (int)type.GetField("count").GetValue(b);
            if (countA != countB)
            {
                differences.Add($"{path}.count: {countA} vs {countB}");
                return;
            }

            Array dataA = (Array)type.GetField("data").GetValue(a);
            Array dataB = (Array)type.GetField("data").GetValue(b);
            for (int i = 0; i < countA; ++i)
            {
                CompareValues($"{path}[{i}]", dataA.GetValue(i), dataB.GetValue(i), visited, differences);
            }

            return;
        }

        foreach (FieldInfo field in type.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic))
        {
            CompareValues($"{path}.{field.Name}", field.GetValue(a), field.GetValue(b), visited, differences);
        }
    }
}
