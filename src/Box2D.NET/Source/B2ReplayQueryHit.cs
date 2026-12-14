// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET
{
    /// <summary>
    /// One result of a recorded spatial query.
    /// </summary>
    public struct B2ReplayQueryHit
    {
        /// <summary>
        /// the shape hit
        /// </summary>
        public B2ShapeId shapeId;

        /// <summary>
        /// the hit point on the shape surface
        /// </summary>
        public B2Pos point;

        /// <summary>
        /// the unit normal vector at the hit point
        /// </summary>
        public Vector2 normal;

        /// <summary>
        /// the query translation fraction
        /// </summary>
        public float fraction;
    }
}
