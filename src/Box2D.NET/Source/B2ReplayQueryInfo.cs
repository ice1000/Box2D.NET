// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET
{
    /// <summary>
    /// A spatial query recorded during a replayed frame, exposed for inspection.
    /// </summary>
    public struct B2ReplayQueryInfo
    {
        /// <summary>
        /// the query type
        /// </summary>
        public B2ReplayQueryType type;

        /// <summary>
        /// the query filter
        /// </summary>
        public B2QueryFilter filter;

        /// <summary>
        /// overlap AABB, relative to origin
        /// </summary>
        public B2AABB aabb;

        /// <summary>
        /// query origin
        /// </summary>
        public B2Pos origin;

        /// <summary>
        /// ray and cast translation
        /// </summary>
        public Vector2 translation;

        /// <summary>
        /// number of recorded results
        /// </summary>
        public int hitCount;
    }
}
