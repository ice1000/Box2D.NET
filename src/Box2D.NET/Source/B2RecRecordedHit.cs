// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET
{
    /// <summary>
    /// One recorded query hit. Which fields are used depends on the query.
    /// </summary>
    internal struct B2RecRecordedHit
    {
        public B2ShapeId id;
        public B2Pos point;
        public Vector2 normal;
        public float fraction;
        public B2PlaneResult plane;
        public float userReturnF;
        public bool userReturnB;
    }
}
