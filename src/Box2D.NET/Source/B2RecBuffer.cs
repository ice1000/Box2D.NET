// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;

namespace Box2D.NET
{
    /// <summary>
    /// Growable byte buffer shared by recordings and snapshots. Pass it by reference.
    /// </summary>
    public struct B2RecBuffer
    {
        public byte[] data;
        public int capacity;
        public int size;

        // Advance the size without storing anything, used to answer snapshot size queries
        public bool countOnly;

        public readonly ReadOnlySpan<byte> AsSpan()
        {
            return new ReadOnlySpan<byte>(data, 0, size);
        }
    }
}
