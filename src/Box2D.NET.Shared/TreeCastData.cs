// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET.Shared
{
    public class TreeCastData
    {
        public B2DynamicTree tree;
        public B2AABB[] tightBoxes;
        public int proxyCount;
        public Vector2[] origins;

        // One array of translations per cast length
        public Vector2[][] translations;
        public B2TreeStats stats;
    }
}
