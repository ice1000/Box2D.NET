// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Opaque handle for incremental playback of a recording.
    /// </summary>
    public sealed class B2Replay
    {
        // first record offset
        internal int headerEnd;

        // length scale used in the recording
        internal float lengthScale;

        // global length scale before this player overrode it, restored on destroy
        internal float previousLengthScale;

        // steps dispatched so far
        internal int frame;

        // total recorded steps, counted once at open
        internal int frameCount;

        // worker count the replay world runs at
        internal int workerCount;

        // dt and sub-steps of the first recorded step
        internal float recordedDt;
        internal int recordedSubStepCount;

        // accumulated world bounds, resolved by the open-time scan
        internal B2AABB bounds;

        // first step that diverged, -1 until then
        internal int divergeFrame;

        // a StepFrame ran out of records without reaching a step
        internal bool atEnd;

        // cursor and replay world. Owns a private copy of the recorded bytes.
        internal B2RecReader rdr;

        // Per-frame query store, reset at the top of each StepFrame
        internal B2RecDrawQuery[] frameQueries;
        internal int frameQueryCount;
        internal B2RecRecordedHit[] frameHits;
        internal int frameHitCount;

        // Live bodies in creation order, tracked from create/destroy ops to drive the viewer outliner.
        // Destroyed slots hold b2_nullBodyId so ordinals stay stable. Rebuilt deterministically on replay.
        internal B2BodyId[] bodyIds;
        internal int bodyIdCount;

        // Size of the frame-0 image used to restart in place, so the replay world id stays stable across a
        // restart or backward scrub. The image is the seed snapshot that follows the header.
        internal int frame0Size;
        internal B2BodyId[] frame0BodyIds;

        // Keyframe ring for fast backward seeks. Captured in increasing-frame order as the replay plays
        // forward. The spacing doubles and the off-grid keyframes are evicted once the memory budget is
        // hit, so memory stays bounded and seek cost grows only once a recording outgrows the budget.
        internal B2RecKeyframe[] keyframes;
        internal int keyframeCount;

        // memory cap in bytes for the kept snapshots
        internal long keyframeBudget;

        // running total of kept snapshot + body-list bytes
        internal long keyframeBytes;

        // finest spacing in frames
        internal int keyframeMinInterval;

        // current spacing, a power-of-two multiple of the min, doubles on eviction
        internal int keyframeInterval;

        // highest frame captured, guards against re-capture while back-stepping
        internal int lastKeyframeFrame;
    }
}
