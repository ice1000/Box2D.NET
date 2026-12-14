// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Runtime.InteropServices;

namespace Box2D.NET
{
    /// <summary>
    /// Recording file header, 32 bytes at offset 0. A snapshot image and then the records follow it.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    internal struct B2RecHeader
    {
        public uint magic; // B2_REC_MAGIC
        public ushort versionMajor; // B2_REC_VERSION_MAJOR
        public ushort versionMinor; // B2_REC_VERSION_MINOR
        public uint reserved2;
        public float lengthScale; // The world length scale
        public byte reserved3;
        public byte pointerWidth; // IntPtr.Size
        public byte bigEndian; // 0 on all supported targets
        public byte validationEnabled; // 1 if built with validation, only for diagnostics on a layout mismatch
        public uint reserved1;
        public ulong snapshotSize; // bytes of snapshot blob after the header
    }
}
