// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Cached contact data stored in the island for fast contiguous iteration.
    /// Avoids touching b2Contact during union-find in b2SplitIsland.
    /// </summary>
    public struct B2ContactLink
    {
        public int contactId;
        public int bodyIdA;
        public int bodyIdB;
    }
}
