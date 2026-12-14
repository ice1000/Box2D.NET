// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;
using static Box2D.NET.B2Recordings;

namespace Box2D.NET
{
    /// <summary>
    /// Snapshot cursor that either writes to a buffer or does bounds checked reads from an image.
    /// C copies whole structures with memcpy. Many of these are classes here, so every field is visited
    /// instead. The same visitor runs in both directions, so reading and writing cannot drift apart.
    /// </summary>
    internal ref struct B2SnapStream
    {
        // Write target
        internal B2RecBuffer buffer;
        internal readonly bool writing;

        // Read source
        internal readonly byte[] data;
        internal int cursor;
        internal readonly int end;

        internal bool ok;

        internal B2SnapStream(B2RecBuffer buffer)
        {
            this.buffer = buffer;
            writing = true;
            ok = true;
        }

        internal B2SnapStream(byte[] data, int offset, int size)
        {
            this.data = data;
            cursor = offset;
            end = offset + size;
            ok = true;
        }

        internal void Bytes(Span<byte> bytes)
        {
            if (writing)
            {
                b2RecBufAppend(ref buffer, bytes);
                return;
            }

            if (ok == false || bytes.Length > end - cursor)
            {
                ok = false;
                return;
            }

            data.AsSpan(cursor, bytes.Length).CopyTo(bytes);
            cursor += bytes.Length;
        }

        /// Visit a value that holds no references, as raw memory
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal void Raw<T>(ref T value) where T : unmanaged
        {
            Bytes(MemoryMarshal.AsBytes(MemoryMarshal.CreateSpan(ref Unsafe.AsRef(in value), 1)));
        }

        /// Visit the first count elements of an array as raw memory
        internal void RawSpan<T>(T[] values, int count) where T : unmanaged
        {
            if (count > 0)
            {
                Bytes(MemoryMarshal.AsBytes(values.AsSpan(0, count)));
            }
        }

        /// Visit a string, null survives the round trip
        internal void String(ref string value)
        {
            if (writing)
            {
                byte[] bytes = value != null ? Encoding.UTF8.GetBytes(value) : Array.Empty<byte>();
                int length = value != null ? bytes.Length : -1;
                Raw(ref length);
                Bytes(bytes);
                return;
            }

            int count = 0;
            Raw(ref count);
            if (ok == false || count < -1 || count > end - cursor)
            {
                ok = false;
                return;
            }

            if (count == -1)
            {
                value = null;
                return;
            }

            value = Encoding.UTF8.GetString(data, cursor, count);
            cursor += count;
        }

        /// Reject a count read from the image before it reaches an allocation. The count must be non negative,
        /// its in-memory footprint must fit in an int, and the stream must hold at least minStreamBytes per
        /// element. A corrupt or truncated image then fails.
        internal bool CheckCount(int count, int memorySize, int minStreamBytes)
        {
            if (ok == false)
            {
                return false;
            }

            if (count < 0 || count > int.MaxValue / memorySize || (long)count * minStreamBytes > end - cursor)
            {
                ok = false;
            }

            return ok;
        }
    }
}
