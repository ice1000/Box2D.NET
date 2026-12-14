// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Cursor over the recorded bytes, passed by reference into every reader.
    /// </summary>
    internal struct B2RecReader
    {
        public byte[] data;
        public int size;
        public int cursor;

        // world created during replay
        public B2WorldId replayWorldId;

        // false on read overrun or id mismatch, a fatal stop
        public bool ok;

        // a StateHash or query failed to reproduce, non-fatal so a viewer can keep playing
        public bool diverged;

        // Scratch for recorded query hits, grown on demand
        public B2RecRecordedHit[] hits;
    }
}
