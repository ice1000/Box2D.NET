// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Cached joint data stored in the island for fast contiguous iteration.
    /// </summary>
    public struct B2JointLink
    {
        public int jointId;
        public int bodyIdA;
        public int bodyIdB;
    }
}
