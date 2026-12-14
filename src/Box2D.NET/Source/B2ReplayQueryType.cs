// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// The kind of a recorded spatial query, matching the public query and cast functions.
    /// </summary>
    public enum B2ReplayQueryType
    {
        b2_replayQueryOverlapAABB,
        b2_replayQueryOverlapShape,
        b2_replayQueryCastRay,
        b2_replayQueryCastShape,
        b2_replayQueryCollideMover,
        b2_replayQueryCastRayClosest,
        b2_replayQueryCastMover,
    }
}
