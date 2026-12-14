// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET.Shared
{
    public class TileWorldData
    {
        public B2BodyId[] groundIds;
        public int groundHead;
        public float bodySpan;
        public float xLeft;
        public float xNext;
        public B2TreeStats stats;
    }
}
