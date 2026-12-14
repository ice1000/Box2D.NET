// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Opaque handle for a recording buffer. Create one, hand it to b2World_StartRecording, then save
    /// its bytes and destroy it. The buffer grows as the world records into it.
    /// </summary>
    public sealed class B2Recording
    {
        internal B2RecBuffer buffer;

        // offset of the 3-byte size field for u24 backpatch
        internal int recordStart;

        // serializes record commits across concurrent threads
        internal B2Mutex mutex;

        // Union of world bounds over every recorded step, written out at stop so a replay can frame
        // the whole motion. haveBounds gates the first union the same way b2World_GetBounds does.
        internal B2AABB accumulatedBounds;
        internal bool haveBounds;
    }
}
