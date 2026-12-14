// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

namespace Box2D.NET
{
    /// <summary>
    /// Static metadata describing a recording, resolved once when the player opens the file.
    /// </summary>
    public struct B2ReplayInfo
    {
        /// <summary>
        /// total recorded steps
        /// </summary>
        public int frameCount;

        /// <summary>
        /// worker count used for the replay world
        /// </summary>
        public int workerCount;

        /// <summary>
        /// dt of the recorded steps
        /// </summary>
        public float timeStep;

        /// <summary>
        /// recorded sub-steps
        /// </summary>
        public int subStepCount;

        /// <summary>
        /// length units per meter in effect when recorded
        /// </summary>
        public float lengthScale;

        /// <summary>
        /// accumulated world bounds over the recording, zero-extent if unavailable
        /// </summary>
        public B2AABB bounds;
    }
}
