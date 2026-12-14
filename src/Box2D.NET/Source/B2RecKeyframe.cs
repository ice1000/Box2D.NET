// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// A restore point captured periodically during forward replay, so a backward seek does not have to
    /// replay from the start.
    /// </summary>
    internal struct B2RecKeyframe
    {
        public byte[] image; // serialized world at the end of this frame, over-allocated
        public int imageSize;
        public int frame; // frame this restores to, a post-step boundary
        public int cursor; // op-stream offset where the next frame resumes
        public B2BodyId[] bodyIds; // outliner list as of this frame
        public int divergeFrame; // divergence latches as of this frame, so a seek reports the linear path's state
        public bool diverged;
    }
}
