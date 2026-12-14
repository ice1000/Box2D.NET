// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2DistanceJoints;
using static Box2D.NET.B2Ids;
using static Box2D.NET.B2Joints;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2MotionLockJoints;
using static Box2D.NET.B2MotorJoints;
using static Box2D.NET.B2MoverJoints;
using static Box2D.NET.B2PogoJoints;
using static Box2D.NET.B2PrismaticJoints;
using static Box2D.NET.B2RecReaders;
using static Box2D.NET.B2Recordings;
using static Box2D.NET.B2RevoluteJoints;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2WeldJoints;
using static Box2D.NET.B2WheelJoints;
using static Box2D.NET.B2Worlds;

namespace Box2D.NET
{
    /// <summary>
    /// Reads recorded calls and issues them again on the replay world.
    /// </summary>
    internal static class B2RecDispatchers
    {
        // Grow an array so that it holds at least need elements. The contents are preserved.
        internal static void b2RecGrow<T>(ref T[] data, int need)
        {
            if (data == null || need > data.Length)
            {
                Array.Resize(ref data, b2MaxInt(need, b2MaxInt(8, data != null ? 2 * data.Length : 0)));
            }
        }

        // Ids have world0 replaced with the replay world's slot index

        private static B2BodyId b2RecMakeBodyId(in B2RecReader rdr, B2BodyId recorded)
        {
            return new B2BodyId(recorded.index1, (ushort)(rdr.replayWorldId.index1 - 1), recorded.generation);
        }

        private static B2ShapeId b2RecMakeShapeId(in B2RecReader rdr, B2ShapeId recorded)
        {
            return new B2ShapeId(recorded.index1, (ushort)(rdr.replayWorldId.index1 - 1), recorded.generation);
        }

        private static B2ChainId b2RecMakeChainId(in B2RecReader rdr, B2ChainId recorded)
        {
            return new B2ChainId(recorded.index1, (ushort)(rdr.replayWorldId.index1 - 1), recorded.generation);
        }

        private static B2JointId b2RecMakeJointId(in B2RecReader rdr, B2JointId recorded)
        {
            return new B2JointId(recorded.index1, (ushort)(rdr.replayWorldId.index1 - 1), recorded.generation);
        }

        // A create op appends its returned id after the args. Replay compares index1 and generation
        // only, since world0 differs between record and replay. A mismatch means structural drift.

        private static void b2RecCheckId(ref B2RecReader rdr, string kind, int gotIndex, uint gotGen, int recIndex, uint recGen)
        {
            if (gotIndex != recIndex || gotGen != recGen)
            {
                b2Log($"b2Replay: {kind} id mismatch (rec index1={recIndex} gen={recGen}, got index1={gotIndex} gen={gotGen})");
                rdr.ok = false;
            }
        }

        private static void b2RecCheckBodyId(ref B2RecReader rdr, B2BodyId got, B2BodyId rec)
        {
            b2RecCheckId(ref rdr, "body", got.index1, got.generation, rec.index1, rec.generation);
        }

        private static void b2RecCheckShapeId(ref B2RecReader rdr, B2ShapeId got, B2ShapeId rec)
        {
            b2RecCheckId(ref rdr, "shape", got.index1, got.generation, rec.index1, rec.generation);
        }

        private static void b2RecCheckChainId(ref B2RecReader rdr, B2ChainId got, B2ChainId rec)
        {
            b2RecCheckId(ref rdr, "chain", got.index1, got.generation, rec.index1, rec.generation);
        }

        private static void b2RecCheckJointId(ref B2RecReader rdr, B2JointId got, B2JointId rec)
        {
            b2RecCheckId(ref rdr, "joint", got.index1, got.generation, rec.index1, rec.generation);
        }

        // Append a created body to the outliner tracking list. Ordinals are creation order and never reused.
        internal static void b2RecTrackBodyCreate(B2Replay player, B2BodyId id)
        {
            b2RecGrow(ref player.bodyIds, player.bodyIdCount + 1);
            player.bodyIds[player.bodyIdCount] = id;
            player.bodyIdCount += 1;
        }

        // Leave a hole so later ordinals do not shift, keeping a stored selection stable across the playthrough
        private static void b2RecTrackBodyDestroy(B2Replay player, B2BodyId id)
        {
            for (int i = 0; i < player.bodyIdCount; ++i)
            {
                if (B2_ID_EQUALS(player.bodyIds[i], id))
                {
                    player.bodyIds[i] = b2_nullBodyId;
                    return;
                }
            }
        }

        // Float bit comparators: compare raw bits so NaN != NaN is handled consistently

        private static bool b2RecF32Differs(float a, float b)
        {
            return BitConverter.SingleToUInt32Bits(a) != BitConverter.SingleToUInt32Bits(b);
        }

        private static bool b2RecVec2Differs(Vector2 a, Vector2 b)
        {
            return b2RecF32Differs(a.X, b.X) || b2RecF32Differs(a.Y, b.Y);
        }

        // Per-frame query stash: push a draw record and copy its hits into frameHits.
        // Ids in hits are already remapped to the replay world by the caller.
        private static ref B2RecDrawQuery b2RecStashQueryBegin(B2Replay player, B2ReplayQueryType type, ReadOnlySpan<B2RecRecordedHit> hits)
        {
            b2RecGrow(ref player.frameQueries, player.frameQueryCount + 1);
            ref B2RecDrawQuery q = ref player.frameQueries[player.frameQueryCount];
            q = new B2RecDrawQuery();
            q.type = type;
            q.hitStart = player.frameHitCount;
            q.hitCount = hits.Length;

            b2RecGrow(ref player.frameHits, player.frameHitCount + hits.Length);
            hits.CopyTo(player.frameHits.AsSpan(player.frameHitCount));
            player.frameHitCount += hits.Length;
            player.frameQueryCount += 1;
            return ref q;
        }

        // Shared context for the query replay trampolines: walks the recorded hits in order and flags
        // any divergence from the re-issued query
        private sealed class B2RecReplayQueryContext
        {
            internal B2Replay player;
            internal int count;
            internal int cursor;

            // The next recorded hit, or a null reference if the query reports more hits than were recorded
            internal ref B2RecRecordedHit Next(B2ShapeId id)
            {
                if (cursor >= count)
                {
                    player.rdr.diverged = true;
                    return ref Unsafe.NullRef<B2RecRecordedHit>();
                }

                ref B2RecRecordedHit h = ref player.rdr.hits[cursor];
                cursor += 1;
                if (id.index1 != h.id.index1 || id.generation != h.id.generation)
                {
                    player.rdr.diverged = true;
                }

                return ref h;
            }
        }

        private static B2RecReplayQueryContext b2RecBeginQueryReplay(B2Replay player, int hitCount)
        {
            return new B2RecReplayQueryContext { player = player, count = hitCount };
        }

        private static void b2RecEndQueryReplay(B2RecReplayQueryContext context)
        {
            if (context.cursor != context.count)
            {
                context.player.rdr.diverged = true;
            }
        }

        private static bool b2RecReplayOverlapTrampoline(B2ShapeId id, object context)
        {
            ref B2RecRecordedHit h = ref ((B2RecReplayQueryContext)context).Next(id);
            return Unsafe.IsNullRef(ref h) == false && h.userReturnB;
        }

        private static float b2RecReplayCastTrampoline(B2ShapeId id, B2Pos point, Vector2 normal, float fraction, ref B2RecReplayQueryContext context)
        {
            ref B2RecRecordedHit h = ref context.Next(id);
            if (Unsafe.IsNullRef(ref h))
            {
                return 0.0f;
            }

            if (b2RecVec2Differs(b2SubPos(point, h.point), Vector2.Zero) || b2RecVec2Differs(normal, h.normal) ||
                b2RecF32Differs(fraction, h.fraction))
            {
                context.player.rdr.diverged = true;
            }

            return h.userReturnF;
        }

        private static bool b2RecReplayPlaneTrampoline(B2ShapeId id, ref B2PlaneResult plane, object context)
        {
            B2RecReplayQueryContext rc = (B2RecReplayQueryContext)context;
            ref B2RecRecordedHit h = ref rc.Next(id);
            if (Unsafe.IsNullRef(ref h))
            {
                return true;
            }

            if (b2RecVec2Differs(plane.plane.normal, h.plane.plane.normal) ||
                b2RecF32Differs(plane.plane.offset, h.plane.plane.offset) || b2RecVec2Differs(plane.point, h.plane.point) ||
                plane.hit != h.plane.hit)
            {
                rc.player.rdr.diverged = true;
            }

            return h.userReturnB;
        }

        // Read the hits of a recorded query into the reader scratch. Returns the hit count.

        private static int b2RecReadHitCount(ref B2RecReader rdr)
        {
            // Every hit holds at least a shape id and a bool
            int count = b2RecR_I32(ref rdr);
            if (b2RecCheckCount(ref rdr, count, sizeof(ulong) + 1) == false)
            {
                return 0;
            }

            b2RecGrow(ref rdr.hits, count);
            return count;
        }

        private static int b2RecReadOverlapHits(ref B2RecReader rdr)
        {
            int count = b2RecReadHitCount(ref rdr);
            for (int i = 0; i < count; ++i)
            {
                ref B2RecRecordedHit h = ref rdr.hits[i];
                h = new B2RecRecordedHit();
                h.id = b2RecMakeShapeId(rdr, b2RecR_SHAPEID(ref rdr));
                h.userReturnB = b2RecR_BOOL(ref rdr);
            }

            b2RecR_TREESTATS(ref rdr);
            return count;
        }

        private static int b2RecReadCastHits(ref B2RecReader rdr)
        {
            int count = b2RecReadHitCount(ref rdr);
            for (int i = 0; i < count; ++i)
            {
                ref B2RecRecordedHit h = ref rdr.hits[i];
                h = new B2RecRecordedHit();
                h.id = b2RecMakeShapeId(rdr, b2RecR_SHAPEID(ref rdr));
                h.point = b2RecR_POSITION(ref rdr);
                h.normal = b2RecR_VEC2(ref rdr);
                h.fraction = b2RecR_F32(ref rdr);
                h.userReturnF = b2RecR_F32(ref rdr);
            }

            b2RecR_TREESTATS(ref rdr);
            return count;
        }

        private static int b2RecReadPlaneHits(ref B2RecReader rdr)
        {
            int count = b2RecReadHitCount(ref rdr);
            for (int i = 0; i < count; ++i)
            {
                ref B2RecRecordedHit h = ref rdr.hits[i];
                h = new B2RecRecordedHit();
                h.id = b2RecMakeShapeId(rdr, b2RecR_SHAPEID(ref rdr));
                h.plane = b2RecR_PLANERESULT(ref rdr);
                h.userReturnB = b2RecR_BOOL(ref rdr);
            }

            return count;
        }

        // Query dispatchers

        private static void b2RecDispatch_QueryOverlapAABB(B2Replay player, B2Pos origin, in B2AABB aabb, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            int count = b2RecReadOverlapHits(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            B2RecReplayQueryContext context = b2RecBeginQueryReplay(player, count);
            b2World_OverlapAABB(rdr.replayWorldId, origin, aabb, filter, b2RecReplayOverlapTrampoline, context);
            b2RecEndQueryReplay(context);

            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryOverlapAABB, rdr.hits.AsSpan(0, count));
            q.filter = filter;
            q.origin = origin;
            q.aabb = aabb;
        }

        private static void b2RecDispatch_QueryOverlapShape(B2Replay player, B2Pos origin, ref B2ShapeProxy proxy, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            int count = b2RecReadOverlapHits(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            B2RecReplayQueryContext context = b2RecBeginQueryReplay(player, count);
            b2World_OverlapShape(rdr.replayWorldId, origin, ref proxy, filter, b2RecReplayOverlapTrampoline, context);
            b2RecEndQueryReplay(context);

            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryOverlapShape, rdr.hits.AsSpan(0, count));
            q.filter = filter;
            q.origin = origin;
            q.proxy = proxy;
        }

        private static void b2RecDispatch_QueryCastRay(B2Replay player, B2Pos origin, Vector2 translation, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            int count = b2RecReadCastHits(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            B2RecReplayQueryContext context = b2RecBeginQueryReplay(player, count);
            b2World_CastRay(rdr.replayWorldId, origin, translation, filter, b2RecReplayCastTrampoline, context);
            b2RecEndQueryReplay(context);

            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryCastRay, rdr.hits.AsSpan(0, count));
            q.filter = filter;
            q.origin = origin;
            q.translation = translation;
        }

        private static void b2RecDispatch_QueryCastShape(B2Replay player, B2Pos origin, ref B2ShapeProxy proxy, Vector2 translation, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            int count = b2RecReadCastHits(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            B2RecReplayQueryContext context = b2RecBeginQueryReplay(player, count);
            b2World_CastShape(rdr.replayWorldId, origin, ref proxy, translation, filter, b2RecReplayCastTrampoline, context);
            b2RecEndQueryReplay(context);

            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryCastShape, rdr.hits.AsSpan(0, count));
            q.filter = filter;
            q.origin = origin;
            q.proxy = proxy;
            q.translation = translation;
        }

        private static void b2RecDispatch_QueryCollideMover(B2Replay player, B2Pos origin, in B2Capsule mover, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            int count = b2RecReadPlaneHits(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            B2RecReplayQueryContext context = b2RecBeginQueryReplay(player, count);
            b2World_CollideMover(rdr.replayWorldId, origin, mover, filter, b2RecReplayPlaneTrampoline, context);
            b2RecEndQueryReplay(context);

            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryCollideMover, rdr.hits.AsSpan(0, count));
            q.filter = filter;
            q.origin = origin;
            q.mover = mover;
        }

        private static void b2RecDispatch_QueryCastRayClosest(B2Replay player, B2Pos origin, Vector2 translation, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            B2RayResult rec = b2RecR_RAYRESULT(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            B2RayResult got = b2World_CastRayClosest(rdr.replayWorldId, origin, translation, filter);
            if (got.hit != rec.hit ||
                (got.hit && (got.shapeId.index1 != rec.shapeId.index1 || got.shapeId.generation != rec.shapeId.generation ||
                             b2RecVec2Differs(b2SubPos(got.point, rec.point), Vector2.Zero) ||
                             b2RecVec2Differs(got.normal, rec.normal) || b2RecF32Differs(got.fraction, rec.fraction))))
            {
                rdr.diverged = true;
            }

            // Stash the closest result as a single pooled hit so the shared draw loop renders its point
            B2RecRecordedHit h = new B2RecRecordedHit();
            h.id = b2RecMakeShapeId(rdr, rec.shapeId);
            h.point = rec.point;
            h.normal = rec.normal;
            h.fraction = rec.fraction;

            ReadOnlySpan<B2RecRecordedHit> hits = new ReadOnlySpan<B2RecRecordedHit>(in h);
            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryCastRayClosest, rec.hit ? hits : default);
            q.filter = filter;
            q.origin = origin;
            q.translation = translation;
        }

        private static void b2RecDispatch_QueryCastMover(B2Replay player, B2Pos origin, in B2Capsule mover, Vector2 translation, in B2QueryFilter filter)
        {
            ref B2RecReader rdr = ref player.rdr;
            float rec = b2RecR_F32(ref rdr);
            if (rdr.ok == false)
            {
                return;
            }

            float got = b2World_CastMover(rdr.replayWorldId, origin, mover, translation, filter);
            if (b2RecF32Differs(got, rec))
            {
                rdr.diverged = true;
            }

            ref B2RecDrawQuery q = ref b2RecStashQueryBegin(player, B2ReplayQueryType.b2_replayQueryCastMover, default);
            q.filter = filter;
            q.origin = origin;
            q.mover = mover;
            q.translation = translation;
        }

        private static void b2RecDispatch_StateHash(ref B2RecReader rdr, ulong hash)
        {
            ulong computed = b2HashWorldState(b2GetWorldFromId(rdr.replayWorldId));
            if (computed != hash)
            {
                b2Log($"b2Replay: StateHash mismatch (recorded=0x{hash:X}, computed=0x{computed:X})");

                // Non-fatal: reading continues so a viewer can show where divergence begins
                rdr.diverged = true;
            }
        }

        // Read one record and issue the call. The argument order must match the writers in B2RecWriters.
        // Returns false at end of file or on a fatal read error.
        internal static bool b2RecDispatchOne(B2Replay player, out B2RecOp opcode)
        {
            ref B2RecReader rdr = ref player.rdr;
            opcode = default;
            if (rdr.cursor >= rdr.size || rdr.ok == false)
            {
                return false;
            }

            opcode = (B2RecOp)b2RecR_U8(ref rdr);
            int payloadSize = b2RecR_U24(ref rdr);
            if (rdr.ok == false)
            {
                return false;
            }

            int payloadStart = rdr.cursor;

            switch (opcode)
            {
                case B2RecOp.DestroyWorld:
                {
                    b2RecR_WORLDID(ref rdr);
                    if (rdr.ok)
                    {
                        // The recorded session ended here. The player owns the replay world's lifetime and tears it
                        // down in b2DestroyReplay, so a viewer can keep drawing the final step.
                    }

                    break;
                }
                case B2RecOp.Step:
                {
                    b2RecR_WORLDID(ref rdr);
                    float dt = b2RecR_F32(ref rdr);
                    int subStepCount = b2RecR_I32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_Step(rdr.replayWorldId, dt, subStepCount);
                    }

                    break;
                }
                case B2RecOp.WorldEnableSleeping:
                {
                    b2RecR_WORLDID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_EnableSleeping(rdr.replayWorldId, flag);
                    }

                    break;
                }
                case B2RecOp.WorldEnableContinuous:
                {
                    b2RecR_WORLDID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_EnableContinuous(rdr.replayWorldId, flag);
                    }

                    break;
                }
                case B2RecOp.WorldSetRestitutionThreshold:
                {
                    b2RecR_WORLDID(ref rdr);
                    float value = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetRestitutionThreshold(rdr.replayWorldId, value);
                    }

                    break;
                }
                case B2RecOp.WorldSetHitEventThreshold:
                {
                    b2RecR_WORLDID(ref rdr);
                    float value = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetHitEventThreshold(rdr.replayWorldId, value);
                    }

                    break;
                }
                case B2RecOp.WorldSetGravity:
                {
                    b2RecR_WORLDID(ref rdr);
                    Vector2 gravity = b2RecR_VEC2(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetGravity(rdr.replayWorldId, gravity);
                    }

                    break;
                }
                case B2RecOp.WorldExplode:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2ExplosionDef def = b2RecR_EXPLOSIONDEF(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_Explode(rdr.replayWorldId, def);
                    }

                    break;
                }
                case B2RecOp.WorldSetContactTuning:
                {
                    b2RecR_WORLDID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    float pushSpeed = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetContactTuning(rdr.replayWorldId, hertz, dampingRatio, pushSpeed);
                    }

                    break;
                }
                case B2RecOp.WorldSetContactRecycleDistance:
                {
                    b2RecR_WORLDID(ref rdr);
                    float recycleDistance = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetContactRecycleDistance(rdr.replayWorldId, recycleDistance);
                    }

                    break;
                }
                case B2RecOp.WorldSetMaxLinearSpeed:
                {
                    b2RecR_WORLDID(ref rdr);
                    float maximumLinearSpeed = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetMaxLinearSpeed(rdr.replayWorldId, maximumLinearSpeed);
                    }

                    break;
                }
                case B2RecOp.WorldEnableWarmStarting:
                {
                    b2RecR_WORLDID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_EnableWarmStarting(rdr.replayWorldId, flag);
                    }

                    break;
                }
                case B2RecOp.WorldRebuildStaticTree:
                {
                    b2RecR_WORLDID(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_RebuildStaticTree(rdr.replayWorldId);
                    }

                    break;
                }
                case B2RecOp.WorldSetRestitutionIterations:
                {
                    b2RecR_WORLDID(ref rdr);
                    int iterations = b2RecR_I32(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_SetRestitutionIterations(rdr.replayWorldId, iterations);
                    }

                    break;
                }
                case B2RecOp.WorldEnableRestitutionPropagation:
                {
                    b2RecR_WORLDID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2World_EnableRestitutionPropagation(rdr.replayWorldId, flag);
                    }

                    break;
                }
                case B2RecOp.CreateBody:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2BodyDef def = b2RecR_BODYDEF(ref rdr);
                    B2BodyId recId = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId gotId = b2CreateBody(rdr.replayWorldId, def);
                        b2RecCheckBodyId(ref rdr, gotId, recId);
                        b2RecTrackBodyCreate(player, gotId);
                    }

                    break;
                }
                case B2RecOp.DestroyBody:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId id = b2RecMakeBodyId(rdr, body);
                        b2RecTrackBodyDestroy(player, id);
                        b2DestroyBody(id);
                    }

                    break;
                }
                case B2RecOp.BodySetTransform:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2Pos position = b2RecR_POSITION(ref rdr);
                    B2Rot rotation = b2RecR_ROT(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId id = b2RecMakeBodyId(rdr, body);
                        b2Body_SetTransform(id, position, rotation);
                    }

                    break;
                }
                case B2RecOp.BodySetLinearVelocity:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    Vector2 v = b2RecR_VEC2(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId id = b2RecMakeBodyId(rdr, body);
                        b2Body_SetLinearVelocity(id, v);
                    }

                    break;
                }
                case B2RecOp.BodySetType:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    int type = b2RecR_I32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetType(b2RecMakeBodyId(rdr, body), (B2BodyType)type);
                    }

                    break;
                }
                case B2RecOp.BodySetName:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    string name = b2RecR_STR(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetName(b2RecMakeBodyId(rdr, body), name);
                    }

                    break;
                }
                case B2RecOp.BodySetAngularVelocity:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float w = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetAngularVelocity(b2RecMakeBodyId(rdr, body), w);
                    }

                    break;
                }
                case B2RecOp.BodySetTargetTransform:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2WorldTransform target = b2RecR_WORLDXF(ref rdr);
                    float timeStep = b2RecR_F32(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetTargetTransform(b2RecMakeBodyId(rdr, body), target, timeStep, wake);
                    }

                    break;
                }
                case B2RecOp.BodyApplyForce:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    Vector2 force = b2RecR_VEC2(ref rdr);
                    B2Pos point = b2RecR_POSITION(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ApplyForce(b2RecMakeBodyId(rdr, body), force, point, wake);
                    }

                    break;
                }
                case B2RecOp.BodyApplyForceToCenter:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    Vector2 force = b2RecR_VEC2(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ApplyForceToCenter(b2RecMakeBodyId(rdr, body), force, wake);
                    }

                    break;
                }
                case B2RecOp.BodyApplyTorque:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float torque = b2RecR_F32(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ApplyTorque(b2RecMakeBodyId(rdr, body), torque, wake);
                    }

                    break;
                }
                case B2RecOp.BodyClearForces:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ClearForces(b2RecMakeBodyId(rdr, body));
                    }

                    break;
                }
                case B2RecOp.BodyApplyLinearImpulse:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    Vector2 impulse = b2RecR_VEC2(ref rdr);
                    B2Pos point = b2RecR_POSITION(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ApplyLinearImpulse(b2RecMakeBodyId(rdr, body), impulse, point, wake);
                    }

                    break;
                }
                case B2RecOp.BodyApplyLinearImpulseToCenter:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    Vector2 impulse = b2RecR_VEC2(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ApplyLinearImpulseToCenter(b2RecMakeBodyId(rdr, body), impulse, wake);
                    }

                    break;
                }
                case B2RecOp.BodyApplyAngularImpulse:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float impulse = b2RecR_F32(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_ApplyAngularImpulse(b2RecMakeBodyId(rdr, body), impulse, wake);
                    }

                    break;
                }
                case B2RecOp.BodySetMassData:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2MassData massData = b2RecR_MASSDATA(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetMassData(b2RecMakeBodyId(rdr, body), massData);
                    }

                    break;
                }
                case B2RecOp.BodyUpdateMassFromShapes:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_UpdateMassFromShapes(b2RecMakeBodyId(rdr, body));
                    }

                    break;
                }
                case B2RecOp.BodySetLinearDamping:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float damping = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetLinearDamping(b2RecMakeBodyId(rdr, body), damping);
                    }

                    break;
                }
                case B2RecOp.BodySetAngularDamping:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float damping = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetAngularDamping(b2RecMakeBodyId(rdr, body), damping);
                    }

                    break;
                }
                case B2RecOp.BodySetGravityScale:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float scale = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetGravityScale(b2RecMakeBodyId(rdr, body), scale);
                    }

                    break;
                }
                case B2RecOp.BodySetAwake:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool awake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetAwake(b2RecMakeBodyId(rdr, body), awake);
                    }

                    break;
                }
                case B2RecOp.BodyWakeTouching:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_WakeTouching(b2RecMakeBodyId(rdr, body));
                    }

                    break;
                }
                case B2RecOp.BodyEnableSleeping:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_EnableSleeping(b2RecMakeBodyId(rdr, body), flag);
                    }

                    break;
                }
                case B2RecOp.BodySetSleepThreshold:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float threshold = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetSleepThreshold(b2RecMakeBodyId(rdr, body), threshold);
                    }

                    break;
                }
                case B2RecOp.BodyDisable:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_Disable(b2RecMakeBodyId(rdr, body));
                    }

                    break;
                }
                case B2RecOp.BodyEnable:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_Enable(b2RecMakeBodyId(rdr, body));
                    }

                    break;
                }
                case B2RecOp.BodySetFixedRotation:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetFixedRotation(b2RecMakeBodyId(rdr, body), flag);
                    }

                    break;
                }
                case B2RecOp.BodySetBullet:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetBullet(b2RecMakeBodyId(rdr, body), flag);
                    }

                    break;
                }
                case B2RecOp.BodyEnableContactRecycling:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_EnableContactRecycling(b2RecMakeBodyId(rdr, body), flag);
                    }

                    break;
                }
                case B2RecOp.BodyEnableContactEvents:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_EnableContactEvents(b2RecMakeBodyId(rdr, body), flag);
                    }

                    break;
                }
                case B2RecOp.BodyEnableHitEvents:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_EnableHitEvents(b2RecMakeBodyId(rdr, body), flag);
                    }

                    break;
                }
                case B2RecOp.BodySetSafetyFactor:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    float value = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Body_SetSafetyFactor(b2RecMakeBodyId(rdr, body), value);
                    }

                    break;
                }
                case B2RecOp.CreateCircleShape:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2ShapeDef def = b2RecR_SHAPEDEF(ref rdr);
                    B2Circle circle = b2RecR_CIRCLE(ref rdr);
                    B2ShapeId recId = b2RecR_SHAPEID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId bodyId = b2RecMakeBodyId(rdr, body);
                        B2ShapeId gotId = b2CreateCircleShape(bodyId, def, circle);
                        b2RecCheckShapeId(ref rdr, gotId, recId);
                    }

                    break;
                }
                case B2RecOp.CreateCapsuleShape:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2ShapeDef def = b2RecR_SHAPEDEF(ref rdr);
                    B2Capsule capsule = b2RecR_CAPSULE(ref rdr);
                    B2ShapeId recId = b2RecR_SHAPEID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId bodyId = b2RecMakeBodyId(rdr, body);
                        B2ShapeId gotId = b2CreateCapsuleShape(bodyId, def, capsule);
                        b2RecCheckShapeId(ref rdr, gotId, recId);
                    }

                    break;
                }
                case B2RecOp.CreateSegmentShape:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2ShapeDef def = b2RecR_SHAPEDEF(ref rdr);
                    B2Segment segment = b2RecR_SEGMENT(ref rdr);
                    B2ShapeId recId = b2RecR_SHAPEID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId bodyId = b2RecMakeBodyId(rdr, body);
                        B2ShapeId gotId = b2CreateSegmentShape(bodyId, def, segment);
                        b2RecCheckShapeId(ref rdr, gotId, recId);
                    }

                    break;
                }
                case B2RecOp.CreatePolygonShape:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2ShapeDef def = b2RecR_SHAPEDEF(ref rdr);
                    B2Polygon polygon = b2RecR_POLYGON(ref rdr);
                    B2ShapeId recId = b2RecR_SHAPEID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId bodyId = b2RecMakeBodyId(rdr, body);
                        B2ShapeId gotId = b2CreatePolygonShape(bodyId, def, polygon);
                        b2RecCheckShapeId(ref rdr, gotId, recId);
                    }

                    break;
                }
                case B2RecOp.CreateChainSegmentShape:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2ShapeDef def = b2RecR_SHAPEDEF(ref rdr);
                    B2ChainSegment chainSegment = b2RecR_CHAINSEG(ref rdr);
                    B2ShapeId recId = b2RecR_SHAPEID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId bodyId = b2RecMakeBodyId(rdr, body);
                        B2ShapeId gotId = b2CreateChainSegmentShape(bodyId, def, chainSegment);
                        b2RecCheckShapeId(ref rdr, gotId, recId);
                    }

                    break;
                }
                case B2RecOp.DestroyShape:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    bool updateBodyMass = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2DestroyShape(b2RecMakeShapeId(rdr, shape), updateBodyMass);
                    }

                    break;
                }
                case B2RecOp.ShapeSetDensity:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    float density = b2RecR_F32(ref rdr);
                    bool updateBodyMass = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetDensity(b2RecMakeShapeId(rdr, shape), density, updateBodyMass);
                    }

                    break;
                }
                case B2RecOp.ShapeSetFriction:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    float friction = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetFriction(b2RecMakeShapeId(rdr, shape), friction);
                    }

                    break;
                }
                case B2RecOp.ShapeSetRestitution:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    float restitution = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetRestitution(b2RecMakeShapeId(rdr, shape), restitution);
                    }

                    break;
                }
                case B2RecOp.ShapeSetUserMaterial:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    ulong material = b2RecR_U64(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetUserMaterial(b2RecMakeShapeId(rdr, shape), material);
                    }

                    break;
                }
                case B2RecOp.ShapeSetSurfaceMaterial:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2SurfaceMaterial material = b2RecR_MATERIAL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetSurfaceMaterial(b2RecMakeShapeId(rdr, shape), material);
                    }

                    break;
                }
                case B2RecOp.ShapeSetFilter:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2Filter filter = b2RecR_FILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetFilter(b2RecMakeShapeId(rdr, shape), filter);
                    }

                    break;
                }
                case B2RecOp.ShapeEnableSensorEvents:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_EnableSensorEvents(b2RecMakeShapeId(rdr, shape), flag);
                    }

                    break;
                }
                case B2RecOp.ShapeEnableContactEvents:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_EnableContactEvents(b2RecMakeShapeId(rdr, shape), flag);
                    }

                    break;
                }
                case B2RecOp.ShapeEnablePreSolveEvents:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_EnablePreSolveEvents(b2RecMakeShapeId(rdr, shape), flag);
                    }

                    break;
                }
                case B2RecOp.ShapeEnableHitEvents:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_EnableHitEvents(b2RecMakeShapeId(rdr, shape), flag);
                    }

                    break;
                }
                case B2RecOp.ShapeSetCircle:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2Circle circle = b2RecR_CIRCLE(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetCircle(b2RecMakeShapeId(rdr, shape), circle);
                    }

                    break;
                }
                case B2RecOp.ShapeSetCapsule:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2Capsule capsule = b2RecR_CAPSULE(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetCapsule(b2RecMakeShapeId(rdr, shape), capsule);
                    }

                    break;
                }
                case B2RecOp.ShapeSetSegment:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2Segment segment = b2RecR_SEGMENT(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetSegment(b2RecMakeShapeId(rdr, shape), segment);
                    }

                    break;
                }
                case B2RecOp.ShapeSetPolygon:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2Polygon polygon = b2RecR_POLYGON(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetPolygon(b2RecMakeShapeId(rdr, shape), ref polygon);
                    }

                    break;
                }
                case B2RecOp.ShapeSetChainSegment:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    B2ChainSegment chainSegment = b2RecR_CHAINSEG(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_SetChainSegment(b2RecMakeShapeId(rdr, shape), chainSegment);
                    }

                    break;
                }
                case B2RecOp.ShapeApplyWind:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    Vector2 wind = b2RecR_VEC2(ref rdr);
                    float drag = b2RecR_F32(ref rdr);
                    float lift = b2RecR_F32(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_ApplyWind(b2RecMakeShapeId(rdr, shape), wind, drag, lift, wake);
                    }

                    break;
                }
                case B2RecOp.ShapeApplyBuoyancy:
                {
                    B2ShapeId shape = b2RecR_SHAPEID(ref rdr);
                    Vector2 waterNormal = b2RecR_VEC2(ref rdr);
                    B2Pos waterPosition = b2RecR_POSITION(ref rdr);
                    float density = b2RecR_F32(ref rdr);
                    Vector2 waterVelocity = b2RecR_VEC2(ref rdr);
                    float linearDrag = b2RecR_F32(ref rdr);
                    float angularDrag = b2RecR_F32(ref rdr);
                    bool wake = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Shape_ApplyBuoyancy(b2RecMakeShapeId(rdr, shape), waterNormal, waterPosition, density, waterVelocity, linearDrag, angularDrag, wake);
                    }

                    break;
                }
                case B2RecOp.CreateChain:
                {
                    B2BodyId body = b2RecR_BODYID(ref rdr);
                    B2ChainDef def = b2RecR_CHAINDEF(ref rdr);
                    B2ChainId recId = b2RecR_CHAINID(ref rdr);
                    if (rdr.ok)
                    {
                        B2BodyId bodyId = b2RecMakeBodyId(rdr, body);
                        B2ChainId gotId = b2CreateChain(bodyId, def);
                        b2RecCheckChainId(ref rdr, gotId, recId);
                    }

                    break;
                }
                case B2RecOp.DestroyChain:
                {
                    B2ChainId chain = b2RecR_CHAINID(ref rdr);
                    if (rdr.ok)
                    {
                        b2DestroyChain(b2RecMakeChainId(rdr, chain));
                    }

                    break;
                }
                case B2RecOp.ChainSetSurfaceMaterial:
                {
                    B2ChainId chain = b2RecR_CHAINID(ref rdr);
                    B2SurfaceMaterial material = b2RecR_MATERIAL(ref rdr);
                    int segmentIndex = b2RecR_I32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Chain_SetSurfaceMaterial(b2RecMakeChainId(rdr, chain), material, segmentIndex);
                    }

                    break;
                }
                case B2RecOp.ChainSetAllSurfaceMaterials:
                {
                    B2ChainId chain = b2RecR_CHAINID(ref rdr);
                    B2SurfaceMaterial material = b2RecR_MATERIAL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Chain_SetAllSurfaceMaterials(b2RecMakeChainId(rdr, chain), material);
                    }

                    break;
                }
                case B2RecOp.DestroyJoint:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        b2DestroyJoint(b2RecMakeJointId(rdr, joint));
                    }

                    break;
                }
                case B2RecOp.JointSetLocalFrameA:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    B2Transform localFrame = b2RecR_XF(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_SetLocalFrameA(b2RecMakeJointId(rdr, joint), localFrame);
                    }

                    break;
                }
                case B2RecOp.JointSetLocalFrameB:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    B2Transform localFrame = b2RecR_XF(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_SetLocalFrameB(b2RecMakeJointId(rdr, joint), localFrame);
                    }

                    break;
                }
                case B2RecOp.JointSetCollideConnected:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool shouldCollide = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_SetCollideConnected(b2RecMakeJointId(rdr, joint), shouldCollide);
                    }

                    break;
                }
                case B2RecOp.JointWakeBodies:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_WakeBodies(b2RecMakeJointId(rdr, joint));
                    }

                    break;
                }
                case B2RecOp.JointSetConstraintTuning:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_SetConstraintTuning(b2RecMakeJointId(rdr, joint), hertz, dampingRatio);
                    }

                    break;
                }
                case B2RecOp.JointSetForceThreshold:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float threshold = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_SetForceThreshold(b2RecMakeJointId(rdr, joint), threshold);
                    }

                    break;
                }
                case B2RecOp.JointSetTorqueThreshold:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float threshold = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2Joint_SetTorqueThreshold(b2RecMakeJointId(rdr, joint), threshold);
                    }

                    break;
                }
                case B2RecOp.CreateDistanceJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2DistanceJointDef def = b2RecR_DISTANCEJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateDistanceJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetRestLength:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float length = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetRestLength(b2RecMakeJointId(rdr, joint), length);
                    }

                    break;
                }
                case B2RecOp.DistanceJointEnableSpring:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableSpring = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_EnableSpring(b2RecMakeJointId(rdr, joint), enableSpring);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetSpringForceRange:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float lowerForce = b2RecR_F32(ref rdr);
                    float upperForce = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetSpringForceRange(b2RecMakeJointId(rdr, joint), lowerForce, upperForce);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetSpringHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetSpringHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetSpringDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetSpringDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.DistanceJointEnableLimit:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableLimit = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_EnableLimit(b2RecMakeJointId(rdr, joint), enableLimit);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetLimits:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float minLength = b2RecR_F32(ref rdr);
                    float maxLength = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetLimits(b2RecMakeJointId(rdr, joint), minLength, maxLength);
                    }

                    break;
                }
                case B2RecOp.DistanceJointEnableMotor:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableMotor = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_EnableMotor(b2RecMakeJointId(rdr, joint), enableMotor);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetTargetMotorSpeed:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float motorSpeed = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetTargetMotorSpeed(b2RecMakeJointId(rdr, joint), motorSpeed);
                    }

                    break;
                }
                case B2RecOp.DistanceJointSetMaxMotorForce:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float force = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2DistanceJoint_SetMaxMotorForce(b2RecMakeJointId(rdr, joint), force);
                    }

                    break;
                }
                case B2RecOp.CreateFilterJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2FilterJointDef def = b2RecR_FILTERJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateFilterJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.CreateMotorJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2MotorJointDef def = b2RecR_MOTORJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateMotorJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetLinearVelocity:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    Vector2 velocity = b2RecR_VEC2(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetLinearVelocity(b2RecMakeJointId(rdr, joint), velocity);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetAngularVelocity:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float velocity = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetAngularVelocity(b2RecMakeJointId(rdr, joint), velocity);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetMaxVelocityForce:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float maxForce = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetMaxVelocityForce(b2RecMakeJointId(rdr, joint), maxForce);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetMaxVelocityTorque:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float maxTorque = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetMaxVelocityTorque(b2RecMakeJointId(rdr, joint), maxTorque);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetLinearHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetLinearHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetLinearDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float damping = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetLinearDampingRatio(b2RecMakeJointId(rdr, joint), damping);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetAngularHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetAngularHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetAngularDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float damping = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetAngularDampingRatio(b2RecMakeJointId(rdr, joint), damping);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetMaxSpringForce:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float maxForce = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetMaxSpringForce(b2RecMakeJointId(rdr, joint), maxForce);
                    }

                    break;
                }
                case B2RecOp.MotorJointSetMaxSpringTorque:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float maxTorque = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotorJoint_SetMaxSpringTorque(b2RecMakeJointId(rdr, joint), maxTorque);
                    }

                    break;
                }
                case B2RecOp.CreateMoverJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2MoverJointDef def = b2RecR_MOVERJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateMoverJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.MoverJointSetLinearVelocity:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    Vector2 velocity = b2RecR_VEC2(ref rdr);
                    if (rdr.ok)
                    {
                        b2MoverJoint_SetLinearVelocity(b2RecMakeJointId(rdr, joint), velocity);
                    }

                    break;
                }
                case B2RecOp.MoverJointSetMaxVelocityForce:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    Vector2 maxForce = b2RecR_VEC2(ref rdr);
                    if (rdr.ok)
                    {
                        b2MoverJoint_SetMaxVelocityForce(b2RecMakeJointId(rdr, joint), maxForce);
                    }

                    break;
                }
                case B2RecOp.CreatePogoJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2PogoJointDef def = b2RecR_POGOJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreatePogoJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.PogoJointSetRestLength:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float length = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PogoJoint_SetRestLength(b2RecMakeJointId(rdr, joint), length);
                    }

                    break;
                }
                case B2RecOp.PogoJointSetSpringHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PogoJoint_SetSpringHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.PogoJointSetSpringDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PogoJoint_SetSpringDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.CreatePrismaticJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2PrismaticJointDef def = b2RecR_PRISMATICJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreatePrismaticJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointEnableSpring:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableSpring = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_EnableSpring(b2RecMakeJointId(rdr, joint), enableSpring);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointSetSpringHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_SetSpringHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointSetSpringDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_SetSpringDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointSetTargetTranslation:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float translation = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_SetTargetTranslation(b2RecMakeJointId(rdr, joint), translation);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointEnableLimit:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableLimit = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_EnableLimit(b2RecMakeJointId(rdr, joint), enableLimit);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointSetLimits:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float lower = b2RecR_F32(ref rdr);
                    float upper = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_SetLimits(b2RecMakeJointId(rdr, joint), lower, upper);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointEnableMotor:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableMotor = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_EnableMotor(b2RecMakeJointId(rdr, joint), enableMotor);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointSetTargetMotorSpeed:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float motorSpeed = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_SetTargetMotorSpeed(b2RecMakeJointId(rdr, joint), motorSpeed);
                    }

                    break;
                }
                case B2RecOp.PrismaticJointSetMaxMotorForce:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float force = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2PrismaticJoint_SetMaxMotorForce(b2RecMakeJointId(rdr, joint), force);
                    }

                    break;
                }
                case B2RecOp.CreateRevoluteJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2RevoluteJointDef def = b2RecR_REVOLUTEJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateRevoluteJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointEnableSpring:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableSpring = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_EnableSpring(b2RecMakeJointId(rdr, joint), enableSpring);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetSpringHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetSpringHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetSpringDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetSpringDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetTargetAngle:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float angle = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetTargetAngle(b2RecMakeJointId(rdr, joint), angle);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointEnableLimit:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableLimit = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_EnableLimit(b2RecMakeJointId(rdr, joint), enableLimit);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetLimits:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float lower = b2RecR_F32(ref rdr);
                    float upper = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetLimits(b2RecMakeJointId(rdr, joint), lower, upper);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointEnableMotor:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableMotor = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_EnableMotor(b2RecMakeJointId(rdr, joint), enableMotor);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetTargetMotorSpeed:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float motorSpeed = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetTargetMotorSpeed(b2RecMakeJointId(rdr, joint), motorSpeed);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetMaxMotorTorque:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float torque = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetMaxMotorTorque(b2RecMakeJointId(rdr, joint), torque);
                    }

                    break;
                }
                case B2RecOp.CreateWeldJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2WeldJointDef def = b2RecR_WELDJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateWeldJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.WeldJointSetLinearHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WeldJoint_SetLinearHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.WeldJointSetLinearDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WeldJoint_SetLinearDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.WeldJointSetAngularHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WeldJoint_SetAngularHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.WeldJointSetAngularDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WeldJoint_SetAngularDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.CreateWheelJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2WheelJointDef def = b2RecR_WHEELJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateWheelJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.WheelJointEnableSpring:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableSpring = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_EnableSpring(b2RecMakeJointId(rdr, joint), enableSpring);
                    }

                    break;
                }
                case B2RecOp.WheelJointSetSpringHertz:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float hertz = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_SetSpringHertz(b2RecMakeJointId(rdr, joint), hertz);
                    }

                    break;
                }
                case B2RecOp.WheelJointSetSpringDampingRatio:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float dampingRatio = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_SetSpringDampingRatio(b2RecMakeJointId(rdr, joint), dampingRatio);
                    }

                    break;
                }
                case B2RecOp.WheelJointEnableLimit:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableLimit = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_EnableLimit(b2RecMakeJointId(rdr, joint), enableLimit);
                    }

                    break;
                }
                case B2RecOp.WheelJointSetLimits:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float lower = b2RecR_F32(ref rdr);
                    float upper = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_SetLimits(b2RecMakeJointId(rdr, joint), lower, upper);
                    }

                    break;
                }
                case B2RecOp.WheelJointEnableMotor:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    bool enableMotor = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_EnableMotor(b2RecMakeJointId(rdr, joint), enableMotor);
                    }

                    break;
                }
                case B2RecOp.WheelJointSetTargetMotorSpeed:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float motorSpeed = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_SetTargetMotorSpeed(b2RecMakeJointId(rdr, joint), motorSpeed);
                    }

                    break;
                }
                case B2RecOp.WheelJointSetMaxMotorTorque:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float torque = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2WheelJoint_SetMaxMotorTorque(b2RecMakeJointId(rdr, joint), torque);
                    }

                    break;
                }
                case B2RecOp.CreateMotionLockJoint:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2MotionLockJointDef def = b2RecR_MOTIONLOCKJOINTDEF(ref rdr);
                    B2JointId recId = b2RecR_JOINTID(ref rdr);
                    if (rdr.ok)
                    {
                        def.@base.bodyIdA = b2RecMakeBodyId(rdr, def.@base.bodyIdA);
                        def.@base.bodyIdB = b2RecMakeBodyId(rdr, def.@base.bodyIdB);
                        b2RecCheckJointId(ref rdr, b2CreateMotionLockJoint(rdr.replayWorldId, def), recId);
                    }

                    break;
                }
                case B2RecOp.MotionLockJointEnableLinearLock:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    int axis = b2RecR_I32(ref rdr);
                    bool flag = b2RecR_BOOL(ref rdr);
                    if (rdr.ok)
                    {
                        b2MotionLockJoint_EnableLinearLock(b2RecMakeJointId(rdr, joint), axis, flag);
                    }

                    break;
                }
                case B2RecOp.RevoluteJointSetMaxSpringTorque:
                {
                    B2JointId joint = b2RecR_JOINTID(ref rdr);
                    float torque = b2RecR_F32(ref rdr);
                    if (rdr.ok)
                    {
                        b2RevoluteJoint_SetMaxSpringTorque(b2RecMakeJointId(rdr, joint), torque);
                    }

                    break;
                }
                case B2RecOp.QueryOverlapAABB:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    B2AABB aabb = b2RecR_AABB(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryOverlapAABB(player, origin, aabb, filter);
                    }

                    break;
                }
                case B2RecOp.QueryOverlapShape:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    B2ShapeProxy proxy = b2RecR_SHAPEPROXY(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryOverlapShape(player, origin, ref proxy, filter);
                    }

                    break;
                }
                case B2RecOp.QueryCastRay:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    Vector2 translation = b2RecR_VEC2(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryCastRay(player, origin, translation, filter);
                    }

                    break;
                }
                case B2RecOp.QueryCastShape:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    B2ShapeProxy proxy = b2RecR_SHAPEPROXY(ref rdr);
                    Vector2 translation = b2RecR_VEC2(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryCastShape(player, origin, ref proxy, translation, filter);
                    }

                    break;
                }
                case B2RecOp.QueryCollideMover:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    B2Capsule mover = b2RecR_CAPSULE(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryCollideMover(player, origin, mover, filter);
                    }

                    break;
                }
                case B2RecOp.QueryCastRayClosest:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    Vector2 translation = b2RecR_VEC2(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryCastRayClosest(player, origin, translation, filter);
                    }

                    break;
                }
                case B2RecOp.QueryCastMover:
                {
                    b2RecR_WORLDID(ref rdr);
                    B2Pos origin = b2RecR_POSITION(ref rdr);
                    B2Capsule mover = b2RecR_CAPSULE(ref rdr);
                    Vector2 translation = b2RecR_VEC2(ref rdr);
                    B2QueryFilter filter = b2RecR_QUERYFILTER(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_QueryCastMover(player, origin, mover, translation, filter);
                    }

                    break;
                }
                case B2RecOp.StateHash:
                {
                    b2RecR_WORLDID(ref rdr);
                    ulong hash = b2RecR_U64(ref rdr);
                    if (rdr.ok)
                    {
                        b2RecDispatch_StateHash(ref rdr, hash);
                    }

                    break;
                }
                case B2RecOp.RecordingBounds:
                {
                    B2AABB bounds = b2RecR_AABB(ref rdr);
                    if (rdr.ok)
                    {
                        // Primary resolve is the open-time scan, this keeps the value right if it ever moves earlier
                        player.bounds = bounds;
                    }

                    break;
                }
                default:
                    b2Log($"b2Replay: unknown opcode 0x{(byte)opcode:X2}, skipping {payloadSize} bytes");

                    if (payloadSize > rdr.size - payloadStart)
                    {
                        rdr.ok = false;
                    }
                    else
                    {
                        rdr.cursor = payloadStart + payloadSize;
                    }

                    break;
            }

            return true;
        }
    }
}
