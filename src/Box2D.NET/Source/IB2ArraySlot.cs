// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// A class stored in a <see cref="B2Array{T}"/> that is moved by copying its fields, like the memcpy in the C version.
    /// Removing an element then copies the last element into the removed slot instead of moving the reference,
    /// so every object stays in its slot. This keeps the array order close to the memory order and allocates nothing.
    /// </summary>
    public interface IB2ArraySlot<T>
    {
        void CopyFrom(T other);
    }
}
