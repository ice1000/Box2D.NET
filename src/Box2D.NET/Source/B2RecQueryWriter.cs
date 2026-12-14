// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Per query writer: holds the user callback and context, the local payload buffer, and the hit counter.
    /// This is a class because it travels through the query callback context.
    /// </summary>
    internal class B2RecQueryWriter
    {
        internal b2OverlapResultCallbackFcn overlapFcn;
        internal b2PlaneResultCallbackFcn planeFcn;
        internal object userContext;

        // per call payload
        internal B2RecBuffer buf;

        // offset of the reserved hit count
        internal int countOffset;
        internal int hitCount;
    }

    internal sealed class B2RecCastWriter<T> : B2RecQueryWriter where T : class
    {
        internal b2CastResultCallbackFcn<T> castFcn;
        internal T castContext;
    }
}
