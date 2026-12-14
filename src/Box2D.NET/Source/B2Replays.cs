// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Buffers.Binary;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Cores;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2Ids;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2RecDispatchers;
using static Box2D.NET.B2Recordings;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2Snapshots;
using static Box2D.NET.B2Worlds;

namespace Box2D.NET
{
    /// <summary>
    /// These functions allow you to replay a recorded simulation. This functionality is built to serve
    /// a replay viewer. It is unlikely that any game or application would use these features, so consider
    /// them internal.
    /// </summary>
    public static class B2Replays
    {
        // Keyframe ring tuning. A memory budget caps the snapshots kept. The spacing starts at the min and
        // doubles when adding the next keyframe would exceed the budget, so memory stays bounded and seek
        // cost grows only once a recording outgrows the budget.
        private const int B2_REC_KEYFRAME_INTERVAL_DEFAULT = 16;
        private const long B2_REC_KEYFRAME_BUDGET_DEFAULT = 512 * 1024 * 1024;

        // Snapshot bodies never hit the CreateBody hook the tracker keys on, so the seed world must be
        // walked once to populate the outliner list. Slot order is stable.
        private static void b2RecSeedBodyIds(B2Replay player)
        {
            B2World world = b2GetWorldFromId(player.rdr.replayWorldId);
            player.bodyIdCount = 0;
            int count = world.bodies.count;
            for (int i = 0; i < count; ++i)
            {
                if (world.bodies.data[i].id != i)
                {
                    continue; // free slot
                }

                b2RecTrackBodyCreate(player, b2MakeBodyId(world, i));
            }
        }

        // Walk the records once without dispatching to count steps and read the first step's tuning.
        // The framing is opcode u8 + payload u24 + payload, so we can skip records blind.
        private static void b2RecScanFile(B2Replay player)
        {
            ReadOnlySpan<byte> data = player.rdr.data.AsSpan(player.headerEnd);

            while (data.Length >= 4)
            {
                B2RecOp opcode = (B2RecOp)data[0];
                int payloadSize = data[1] | (data[2] << 8) | (data[3] << 16);
                data = data.Slice(4);
                if (payloadSize > data.Length)
                {
                    break;
                }

                if (opcode == B2RecOp.Step) // [u32 world][f32 dt][i32 subStepCount]
                {
                    player.frameCount += 1;
                    if (player.frameCount == 1 && payloadSize >= 12)
                    {
                        player.recordedDt = BinaryPrimitives.ReadSingleLittleEndian(data.Slice(4));
                        player.recordedSubStepCount = BinaryPrimitives.ReadInt32LittleEndian(data.Slice(8));
                    }
                }
                else if (opcode == B2RecOp.RecordingBounds && payloadSize >= 16) // [f32 lo.x][lo.y][hi.x][hi.y]
                {
                    // Little-endian floats match the B2AABB layout, the header already rejected big-endian files
                    player.bounds = MemoryMarshal.Read<B2AABB>(data);
                }

                data = data.Slice(payloadSize);
            }
        }

        /// <summary>
        /// Open a recording for incremental playback. The player copies the bytes, so you may reuse or destroy
        /// the source buffer immediately after this call. This overrides the global length units per meter until
        /// the player is destroyed.
        /// @param data Recorded bytes
        /// @param size Number of recorded bytes
        /// @param workerCount Worker count for the replay world. 0 uses the serial single-worker fallback.
        /// @return A player handle, or null if the recording is malformed
        /// </summary>
        public static B2Replay b2CreateReplay(byte[] data, int size, int workerCount)
        {
            if (data == null || size < B2_REC_HEADER_SIZE || size > data.Length)
            {
                b2Log("b2CreateReplay: recording too small");
                return null;
            }

            // Validate the header before copying anything
            B2RecHeader hdr = MemoryMarshal.Read<B2RecHeader>(data);

            if (hdr.magic != B2_REC_MAGIC)
            {
                b2Log($"b2CreateReplay: bad magic (got 0x{hdr.magic:X8})");
                return null;
            }

            if (hdr.versionMajor != B2_REC_VERSION_MAJOR || hdr.versionMinor != B2_REC_VERSION_MINOR)
            {
                b2Log($"b2CreateReplay: version mismatch (file={hdr.versionMajor}.{hdr.versionMinor}, runtime={B2_REC_VERSION_MAJOR}.{B2_REC_VERSION_MINOR})");
                return null;
            }

            if (hdr.pointerWidth != IntPtr.Size)
            {
                b2Log($"b2CreateReplay: pointer width mismatch (file={hdr.pointerWidth}, runtime={IntPtr.Size})");
                return null;
            }

            if (hdr.bigEndian != 0)
            {
                b2Log("b2CreateReplay: big-endian recording not supported");
                return null;
            }

            // Every recording is snapshot-seeded: the blob sits between the header and the op stream
            if (hdr.snapshotSize == 0 || hdr.snapshotSize > (ulong)(size - B2_REC_HEADER_SIZE))
            {
                b2Log("b2CreateReplay: missing or oversized snapshot");
                return null;
            }

            B2Replay player = new B2Replay();
            player.frame0Size = (int)hdr.snapshotSize;
            player.headerEnd = B2_REC_HEADER_SIZE + player.frame0Size;
            player.lengthScale = hdr.lengthScale;
            player.previousLengthScale = b2GetLengthUnitsPerMeter();
            player.workerCount = workerCount;
            player.divergeFrame = -1;

            // Own a private copy of the bytes so the caller can reuse its buffer right after this call
            player.rdr.data = data.AsSpan(0, size).ToArray();
            player.rdr.size = size;
            player.rdr.cursor = player.headerEnd; // past header and the snapshot blob
            player.rdr.ok = true;

            player.keyframeBudget = B2_REC_KEYFRAME_BUDGET_DEFAULT;
            player.keyframeMinInterval = B2_REC_KEYFRAME_INTERVAL_DEFAULT;
            player.keyframeInterval = B2_REC_KEYFRAME_INTERVAL_DEFAULT;

            // Override the global length scale with the recording's so replay reproduces the same constants.
            // This is global engine state and affects the caller's other worlds, so the previous value was
            // captured above and is restored in b2DestroyReplay.
            if (hdr.lengthScale > 0.0f)
            {
                b2SetLengthUnitsPerMeter(hdr.lengthScale);
            }

            // Count steps and read the first step's tuning so the viewer can show length and hz up front
            b2RecScanFile(player);

            // Deserialize the seed snapshot to stand up the replay world. The op stream that follows is the
            // hook log. The blob doubles as the frame-0 restore image.
            player.rdr.replayWorldId = b2CreateWorldFromSnapshot(player.rdr.data, B2_REC_HEADER_SIZE, player.frame0Size, workerCount);
            if (b2World_IsValid(player.rdr.replayWorldId) == false)
            {
                b2Log("b2CreateReplay: snapshot deserialize failed");
                b2DestroyReplay(player);
                return null;
            }

            // The seed snapshot holds the bodies present when recording began. Only post-snapshot creates
            // reach the tracker, so seed the outliner list directly from the restored world
            b2RecSeedBodyIds(player);

            // Stash the frame-0 list so a restart or backward scrub rolls the outliner back to it
            player.frame0BodyIds = player.bodyIds.AsSpan(0, player.bodyIdCount).ToArray();

            return player;
        }

        private static long b2GetKeyframeBytes(in B2RecKeyframe kf)
        {
            return kf.image.Length + (long)kf.bodyIds.Length * Unsafe.SizeOf<B2BodyId>();
        }

        // Capture a restore point for the just-completed frame. rdr.cursor already sits at the next frame's
        // Step, so this records the exact resume position next to a full world image plus the outliner and
        // divergence state forward stepping would otherwise have to rebuild.
        private static void b2RecCaptureKeyframe(B2Replay player)
        {
            // The keyframe takes ownership of the buffer, so there is no second full-size alloc and copy. The
            // buffer over-allocates, so the budget tracks its capacity, not its size.
            B2RecBuffer buf = new B2RecBuffer();
            b2SerializeWorld(b2GetWorldFromId(player.rdr.replayWorldId), ref buf);

            B2RecKeyframe keyframe;
            keyframe.image = buf.data;
            keyframe.imageSize = buf.size;
            keyframe.frame = player.frame;
            keyframe.cursor = player.rdr.cursor;
            keyframe.bodyIds = player.bodyIds.AsSpan(0, player.bodyIdCount).ToArray();
            keyframe.divergeFrame = player.divergeFrame;
            keyframe.diverged = player.rdr.diverged;

            long newBytes = b2GetKeyframeBytes(keyframe);

            // Make room under the budget: doubling the spacing drops the off-grid keyframes, roughly halving
            // the bytes, until the new keyframe fits or only it remains. The budget is soft in the corner
            // where a single snapshot already exceeds it.
            while (player.keyframeCount > 0 && player.keyframeBytes + newBytes > player.keyframeBudget)
            {
                player.keyframeInterval *= 2;
                int kept = 0;
                long keptBytes = 0;
                for (int i = 0; i < player.keyframeCount; ++i)
                {
                    B2RecKeyframe kf = player.keyframes[i];
                    if (kf.frame % player.keyframeInterval == 0)
                    {
                        player.keyframes[kept] = kf;
                        keptBytes += b2GetKeyframeBytes(kf);
                        kept += 1;
                    }
                }

                bool progress = kept < player.keyframeCount;

                // Release the images of the dropped keyframes
                Array.Clear(player.keyframes, kept, player.keyframeCount - kept);
                player.keyframeCount = kept;
                player.keyframeBytes = keptBytes;
                if (progress == false)
                {
                    break;
                }
            }

            b2RecGrow(ref player.keyframes, player.keyframeCount + 1);
            player.keyframes[player.keyframeCount] = keyframe;
            player.keyframeBytes += newBytes;
            player.keyframeCount += 1;
            player.lastKeyframeFrame = player.frame;
        }

        private static void b2RecSetBodyIds(B2Replay player, B2BodyId[] bodyIds)
        {
            b2RecGrow(ref player.bodyIds, bodyIds.Length);
            bodyIds.CopyTo(player.bodyIds, 0);
            player.bodyIdCount = bodyIds.Length;
        }

        // Restore the world and player state from a keyframe, so a backward seek resumes from it instead of
        // frame 0. Mirrors b2Replay_Restart but targets a mid-stream image. b2World_RestoreFromSnapshot is in
        // place, so the replay world id stays stable.
        private static void b2ReplayRestoreKeyframe(B2Replay player, in B2RecKeyframe kf)
        {
            if (b2World_RestoreFromSnapshot(player.rdr.replayWorldId, kf.image, kf.imageSize) == false)
            {
                player.rdr.ok = false;
                return;
            }

            player.rdr.cursor = kf.cursor;
            player.rdr.ok = true;
            player.rdr.diverged = kf.diverged;
            player.frame = kf.frame;
            player.divergeFrame = kf.divergeFrame;
            player.atEnd = false;

            b2RecSetBodyIds(player, kf.bodyIds);
        }

        /// <summary>
        /// Advance the replay by one recorded step.
        /// @return true if a step executed, false once the end of the recording is reached
        /// </summary>
        public static bool b2Replay_StepFrame(B2Replay player)
        {
            if (player.atEnd)
            {
                return false;
            }

            // Reset per-frame query store before dispatching new records
            player.frameQueryCount = 0;
            player.frameHitCount = 0;

            // Run this frame's Step, then consume the records that trail it (StateHash, queries, any
            // between-frame mutators) up to the next Step. The queries and hash for a frame are recorded
            // after its Step, so grouping them with that Step keeps them paired with the world state they
            // were computed against. Stopping before the next Step is what advances exactly one frame.
            bool stepped = false;
            for (;;)
            {
                // Peek the next opcode without consuming it. The next frame's Step ends this frame.
                if (player.rdr.cursor >= player.rdr.size || player.rdr.ok == false)
                {
                    player.atEnd = true;
                    return stepped;
                }

                if (stepped && player.rdr.data[player.rdr.cursor] == (byte)B2RecOp.Step)
                {
                    // Capture a keyframe at the interval. The guard skips frames already covered, so
                    // re-stepping a gap during a backward seek never re-captures.
                    if (player.frame > player.lastKeyframeFrame && player.frame % player.keyframeInterval == 0)
                    {
                        b2RecCaptureKeyframe(player);
                    }

                    return true;
                }

                if (b2RecDispatchOne(player, out B2RecOp opcode) == false)
                {
                    player.atEnd = true;
                    return stepped;
                }

                if (opcode == B2RecOp.Step)
                {
                    player.frame += 1;
                    stepped = true;
                }

                // Latch the first frame that diverged for the timeline marker
                if (player.divergeFrame < 0 && player.rdr.diverged)
                {
                    player.divergeFrame = player.frame;
                }
            }
        }

        /// <summary>
        /// Rewind the player to the first step. The replay world is restored in place so its id stays valid.
        /// </summary>
        public static void b2Replay_Restart(B2Replay player)
        {
            // Restore the frame-0 image in place so the replay world id stays stable across a restart or
            // backward scrub. Stepping resumes at the first Step, which rebuilds the body
            // list deterministically.
            if (b2World_RestoreFromSnapshot(player.rdr.replayWorldId, player.rdr.data, B2_REC_HEADER_SIZE, player.frame0Size) == false)
            {
                player.rdr.ok = false;
                return;
            }

            // Stepping resumes at the first Step, which sits right after the header and snapshot blob
            player.rdr.cursor = player.headerEnd;
            player.rdr.ok = true;
            player.rdr.diverged = false;
            player.frame = 0;
            player.divergeFrame = -1;
            player.atEnd = false;

            // Frame 0 is the pre-step snapshot, so it has no recorded queries. Clear the per-frame store so
            // the last stepped frame's queries do not linger on a load or a backward scrub to the start.
            player.frameQueryCount = 0;
            player.frameHitCount = 0;

            // Roll the outliner body list back to its frame-0 contents
            b2RecSetBodyIds(player, player.frame0BodyIds);
        }

        /// <summary>
        /// Get the id of the replayed world.
        /// </summary>
        public static B2WorldId b2Replay_GetWorldId(B2Replay player)
        {
            return player != null ? player.rdr.replayWorldId : b2_nullWorldId;
        }

        /// <summary>
        /// Get the number of steps replayed so far.
        /// </summary>
        public static int b2Replay_GetFrame(B2Replay player)
        {
            return player != null ? player.frame : 0;
        }

        /// <summary>
        /// Seek to a recorded step. Seeking backward rewinds and re-runs from the nearest keyframe. Clamps
        /// to the recording bounds.
        /// </summary>
        public static void b2Replay_SeekFrame(B2Replay player, int targetFrame)
        {
            if (player == null)
            {
                return;
            }

            if (targetFrame < 0)
            {
                targetFrame = 0;
            }

            // Resume from the nearest keyframe strictly below the target when it beats the current cursor.
            // A backward seek must restore since the cursor cannot rewind. A forward seek restores only when
            // a keyframe sits ahead of the cursor, capping a long forward fling at one keyframe interval of
            // replay instead of every intervening frame. Strictly below so the step loop still runs the
            // target frame and regenerates its per-frame query store, body list, and divergence latch
            // exactly as a plain forward replay would.
            int best = -1;
            for (int i = 0; i < player.keyframeCount; ++i)
            {
                int frame = player.keyframes[i].frame;
                if (frame < targetFrame && (best == -1 || frame > player.keyframes[best].frame))
                {
                    best = i;
                }
            }

            if (targetFrame < player.frame)
            {
                if (best != -1)
                {
                    b2ReplayRestoreKeyframe(player, player.keyframes[best]);
                }
                else
                {
                    b2Replay_Restart(player);
                }
            }
            else if (best != -1 && player.keyframes[best].frame > player.frame)
            {
                b2ReplayRestoreKeyframe(player, player.keyframes[best]);
            }

            while (player.frame < targetFrame && b2Replay_StepFrame(player))
            {
            }
        }

        /// <summary>
        /// Get static metadata for the recording (frame count, recorded tuning, time).
        /// </summary>
        public static B2ReplayInfo b2Replay_GetInfo(B2Replay player)
        {
            B2ReplayInfo info = new B2ReplayInfo();
            if (player != null)
            {
                info.frameCount = player.frameCount;
                info.workerCount = player.workerCount;
                info.timeStep = player.recordedDt;
                info.subStepCount = player.recordedSubStepCount;
                info.lengthScale = player.lengthScale;
                info.bounds = player.bounds;
            }

            return info;
        }

        /// <summary>
        /// Returns true once the end of the recording has been reached.
        /// </summary>
        public static bool b2Replay_IsAtEnd(B2Replay player)
        {
            return player != null ? player.atEnd : true;
        }

        /// <summary>
        /// Returns true if a recorded state hash failed to reproduce, meaning replay diverged.
        /// </summary>
        public static bool b2Replay_HasDiverged(B2Replay player)
        {
            return player != null ? player.rdr.diverged : false;
        }

        /// <summary>
        /// Get the first step at which replay diverged, or -1 if it has not diverged.
        /// </summary>
        public static int b2Replay_GetDivergeFrame(B2Replay player)
        {
            return player != null ? player.divergeFrame : -1;
        }

        /// <summary>
        /// Tune the keyframe ring used to speed up backward seeking. A keyframe is a periodic snapshot the
        /// player restores from instead of replaying from the start, trading memory for seek speed.
        /// @param player the recording player
        /// @param budgetBytes Memory cap for the kept snapshots. The spacing widens to stay under it. Ignored if not positive.
        /// @param minIntervalFrames Finest spacing between keyframes, in frames. Ignored if not positive.
        /// </summary>
        public static void b2Replay_SetKeyframePolicy(B2Replay player, long budgetBytes, int minIntervalFrames)
        {
            if (player == null)
            {
                return;
            }

            if (budgetBytes > 0)
            {
                player.keyframeBudget = budgetBytes;
            }

            if (minIntervalFrames > 0)
            {
                player.keyframeMinInterval = minIntervalFrames;
            }

            // Drop the ring so it repopulates under the new policy on the next replay
            player.keyframes = null;
            player.keyframeCount = 0;
            player.keyframeBytes = 0;
            player.keyframeInterval = player.keyframeMinInterval;
            player.lastKeyframeFrame = 0;
        }

        /// <summary>
        /// Get the keyframe memory budget in bytes.
        /// </summary>
        public static long b2Replay_GetKeyframeBudget(B2Replay player)
        {
            return player != null ? player.keyframeBudget : 0;
        }

        /// <summary>
        /// Get the finest keyframe spacing in frames.
        /// </summary>
        public static int b2Replay_GetKeyframeMinInterval(B2Replay player)
        {
            return player != null ? player.keyframeMinInterval : 0;
        }

        /// <summary>
        /// Get the current keyframe spacing in frames. Starts at the min interval and doubles as the ring
        /// evicts to stay under budget, so it reflects the effective backward-seek granularity right now.
        /// </summary>
        public static int b2Replay_GetKeyframeInterval(B2Replay player)
        {
            return player != null ? player.keyframeInterval : 0;
        }

        /// <summary>
        /// Get the memory currently held by keyframe snapshots, in bytes.
        /// </summary>
        public static long b2Replay_GetKeyframeBytes(B2Replay player)
        {
            return player != null ? player.keyframeBytes : 0;
        }

        /// <summary>
        /// Close a player and destroy its replay world.
        /// </summary>
        public static void b2DestroyReplay(B2Replay player)
        {
            if (player == null)
            {
                return;
            }

            if (b2World_IsValid(player.rdr.replayWorldId))
            {
                b2DestroyWorld(player.rdr.replayWorldId);
            }

            // Restore the global length scale.
            b2SetLengthUnitsPerMeter(player.previousLengthScale);

            // Release the recorded bytes and the keyframes even if the caller holds on to the handle
            player.rdr = new B2RecReader();
            player.keyframes = null;
            player.keyframeCount = 0;
            player.atEnd = true;
        }

        private static void b2RecDrawBox(in B2DebugDraw draw, in B2WorldTransform transform, in B2AABB box, B2HexColor color)
        {
            Vector2 lower = box.lowerBound;
            Vector2 upper = box.upperBound;
            ReadOnlySpan<Vector2> vs = stackalloc Vector2[4] { lower, new Vector2(upper.X, lower.Y), upper, new Vector2(lower.X, upper.Y) };
            draw.DrawPolygonFcn?.Invoke(transform, vs, 4, color, draw.context);
        }

        // Highlight each reported overlap shape by its AABB. Skip any destroyed since the query,
        // per the b2Shape_GetBounds contract that overlap results may contain stale shapes.
        private static void b2RecDrawHitAABBs(ReadOnlySpan<B2RecRecordedHit> hits, in B2DebugDraw draw)
        {
            B2WorldTransform identity = new B2WorldTransform(new B2Pos(0.0f, 0.0f), b2Rot_identity);
            foreach (ref readonly B2RecRecordedHit h in hits)
            {
                if (b2Shape_IsValid(h.id))
                {
                    b2RecDrawBox(draw, identity, b2Shape_GetBounds(h.id), B2HexColor.b2_colorMagenta);
                }
            }
        }

        // Per-hit point + short normal
        private static void b2RecDrawHitPoints(ReadOnlySpan<B2RecRecordedHit> hits, in B2DebugDraw draw, B2HexColor color, B2HexColor normalColor)
        {
            foreach (ref readonly B2RecRecordedHit h in hits)
            {
                draw.DrawPointFcn?.Invoke(h.point, 4.0f, color, draw.context);
                draw.DrawLineFcn?.Invoke(h.point, b2OffsetPos(h.point, b2MulSV(0.2f, h.normal)), normalColor, draw.context);
            }
        }

        // The mover capsule is relative to the query origin
        private static void b2RecDrawMover(in B2RecDrawQuery q, in B2DebugDraw draw, B2HexColor color)
        {
            B2Pos c1 = b2OffsetPos(q.origin, q.mover.center1);
            B2Pos c2 = b2OffsetPos(q.origin, q.mover.center2);
            draw.DrawSolidCapsuleFcn?.Invoke(c1, c2, q.mover.radius, color, draw.context);
        }

        /// <summary>
        /// Draw spatial queries recorded during the most recently replayed frame. Call after b2World_Draw
        /// so queries are layered on top of the world.
        /// @param player A valid player handle
        /// @param draw Debug draw callbacks. Null draw functions are skipped.
        /// @param queryIndex Index into the frame's queries to draw, or -1 to draw all of them.
        /// </summary>
        public static void b2Replay_DrawFrameQueries(B2Replay player, in B2DebugDraw draw, int queryIndex)
        {
            if (player == null)
            {
                return;
            }

            // queryIndex < 0 draws all queries, otherwise just the one selected in the viewer
            for (int qi = 0; qi < player.frameQueryCount; ++qi)
            {
                if (queryIndex >= 0 && qi != queryIndex)
                {
                    continue;
                }

                ref B2RecDrawQuery q = ref player.frameQueries[qi];
                ReadOnlySpan<B2RecRecordedHit> hits = player.frameHits.AsSpan(q.hitStart, q.hitCount);

                switch (q.type)
                {
                    case B2ReplayQueryType.b2_replayQueryCastRay:
                    case B2ReplayQueryType.b2_replayQueryCastRayClosest:
                        // Ray origin to endpoint
                        draw.DrawLineFcn?.Invoke(q.origin, b2OffsetPos(q.origin, q.translation), B2HexColor.b2_colorYellow, draw.context);
                        b2RecDrawHitPoints(hits, draw, B2HexColor.b2_colorYellow, B2HexColor.b2_colorLightYellow);
                        break;

                    case B2ReplayQueryType.b2_replayQueryCastShape:
                        // Shape cast: draw per-hit points along the swept path
                        b2RecDrawHitPoints(hits, draw, B2HexColor.b2_colorSkyBlue, B2HexColor.b2_colorLightSkyBlue);
                        break;

                    case B2ReplayQueryType.b2_replayQueryCastMover:
                        b2RecDrawMover(q, draw, B2HexColor.b2_colorLightSkyBlue);
                        break;

                    case B2ReplayQueryType.b2_replayQueryOverlapAABB:
                        // The query box is relative to the query origin
                        b2RecDrawBox(draw, new B2WorldTransform(q.origin, b2Rot_identity), q.aabb, B2HexColor.b2_colorLimeGreen);
                        b2RecDrawHitAABBs(hits, draw);
                        break;

                    case B2ReplayQueryType.b2_replayQueryOverlapShape:
                        // The proxy points are relative to the query origin
                        if (q.proxy.count == 1)
                        {
                            draw.DrawCircleFcn?.Invoke(b2OffsetPos(q.origin, q.proxy.points[0]), q.proxy.radius, B2HexColor.b2_colorLimeGreen, draw.context);
                        }
                        else if (q.proxy.count >= 2)
                        {
                            draw.DrawPolygonFcn?.Invoke(new B2WorldTransform(q.origin, b2Rot_identity), q.proxy.points.AsSpan(), q.proxy.count,
                                B2HexColor.b2_colorLimeGreen, draw.context);
                        }

                        b2RecDrawHitAABBs(hits, draw);
                        break;

                    case B2ReplayQueryType.b2_replayQueryCollideMover:
                        // The mover capsule and the collision planes are relative to the query origin
                        b2RecDrawMover(q, draw, B2HexColor.b2_colorTan);

                        // Per-hit plane point and normal
                        foreach (ref readonly B2RecRecordedHit h in hits)
                        {
                            if (h.plane.hit)
                            {
                                B2Pos point = b2OffsetPos(q.origin, h.plane.point);
                                B2Pos np = b2OffsetPos(point, b2MulSV(0.2f, h.plane.plane.normal));
                                draw.DrawLineFcn?.Invoke(point, np, B2HexColor.b2_colorOrange, draw.context);
                            }
                        }

                        break;
                }
            }
        }

        /// <summary>
        /// Get the number of spatial queries recorded for the most recently replayed frame.
        /// </summary>
        public static int b2Replay_GetFrameQueryCount(B2Replay player)
        {
            return player != null ? player.frameQueryCount : 0;
        }

        /// <summary>
        /// Get a recorded query from the most recently replayed frame by index.
        /// </summary>
        public static B2ReplayQueryInfo b2Replay_GetFrameQuery(B2Replay player, int index)
        {
            B2ReplayQueryInfo info = new B2ReplayQueryInfo();
            if (player == null || index < 0 || index >= player.frameQueryCount)
            {
                return info;
            }

            ref B2RecDrawQuery q = ref player.frameQueries[index];
            info.type = q.type;
            info.filter = q.filter;
            info.aabb = q.aabb;
            info.origin = q.origin;
            info.translation = q.translation;
            info.hitCount = q.hitCount;
            return info;
        }

        /// <summary>
        /// Get one result of a recorded query from the most recently replayed frame.
        /// </summary>
        public static B2ReplayQueryHit b2Replay_GetFrameQueryHit(B2Replay player, int queryIndex, int hitIndex)
        {
            B2ReplayQueryHit hit = new B2ReplayQueryHit();
            if (player == null || queryIndex < 0 || queryIndex >= player.frameQueryCount)
            {
                return hit;
            }

            ref B2RecDrawQuery q = ref player.frameQueries[queryIndex];
            if (hitIndex < 0 || hitIndex >= q.hitCount)
            {
                return hit;
            }

            ref B2RecRecordedHit h = ref player.frameHits[q.hitStart + hitIndex];
            hit.shapeId = h.id;
            hit.point = h.point;
            hit.normal = h.normal;
            hit.fraction = h.fraction;
            return hit;
        }

        /// <summary>
        /// Get the number of body slots tracked for the outliner. This is the creation-order span and
        /// includes holes for destroyed bodies, so it only grows as the replay advances.
        /// </summary>
        public static int b2Replay_GetBodyCount(B2Replay player)
        {
            return player != null ? player.bodyIdCount : 0;
        }

        /// <summary>
        /// Get a tracked body by creation ordinal. Returns b2_nullBodyId for a destroyed slot, an ordinal
        /// not yet reached at the current frame, or an out-of-range index. Validate with b2Body_IsValid.
        /// </summary>
        public static B2BodyId b2Replay_GetBodyId(B2Replay player, int index)
        {
            if (player == null || index < 0 || index >= player.bodyIdCount)
            {
                return b2_nullBodyId;
            }

            return player.bodyIds[index];
        }

        /// <summary>
        /// Replay a recording by re-running the engine and asserting recorded ids and state match.
        /// @param data Recorded bytes.
        /// @param size Number of recorded bytes
        /// @param workerCount Worker count to use for replay. 0 uses the serial single-worker fallback.
        /// @return true if replay completed without divergence, false on any mismatch
        /// </summary>
        public static bool b2ValidateRecording(byte[] data, int size, int workerCount)
        {
            B2Replay player = b2CreateReplay(data, size, workerCount);
            if (player == null)
            {
                return false;
            }

            while (b2Replay_StepFrame(player))
            {
                if (player.rdr.diverged)
                {
                    break;
                }
            }

            bool ok = player.rdr.ok && player.rdr.diverged == false;
            b2DestroyReplay(player);
            return ok;
        }
    }
}
