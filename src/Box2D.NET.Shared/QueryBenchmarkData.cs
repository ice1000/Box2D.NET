// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET.Shared
{
    public class QueryBenchmarkData
    {
        public B2Pos[] origins;
        public Vector2[] translations;
        public B2BodyId paddleId;
        public B2TreeStats stats;
        public float paddleMinX;
        public float paddleMaxX;
    }
}
