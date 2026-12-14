// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET
{
    /// <summary>
    /// Pooled draw record for a query replayed this frame. The hits are a range of B2Replay.frameHits.
    /// </summary>
    internal struct B2RecDrawQuery
    {
        public B2ReplayQueryType type;
        public B2QueryFilter filter;
        public B2AABB aabb;
        public B2ShapeProxy proxy;
        public B2Capsule mover;
        public B2Pos origin;
        public Vector2 translation;
        public int hitStart;
        public int hitCount;
    }
}
