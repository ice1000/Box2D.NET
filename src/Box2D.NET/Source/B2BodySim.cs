// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET
{
    /// <summary>
    /// Body simulation data used for integration of position and velocity
    /// Transform data used for collision and solver preparation.
    /// </summary>
    public class B2BodySim : IB2ArraySlot<B2BodySim>
    {
        /// <summary>
        /// transform for body origin, double translation in large world mode
        /// </summary>
        public B2WorldTransform transform;

        /// <summary>
        /// center of mass position in world space
        /// </summary>
        public B2Pos center;

        /// <summary>
        /// previous rotation and COM for TOI
        /// </summary>
        public B2Rot rotation0;
        public B2Pos center0;

        /// <summary>
        /// location of center of mass relative to the body origin
        /// </summary>
        public Vector2 localCenter;

        public Vector2 force;
        public float torque;

        /// <summary>
        /// inverse inertia
        /// </summary>
        public float invMass;
        public float invInertia;

        public float minExtent;
        public float maxExtent;
        public float linearDamping;
        public float angularDamping;
        public float gravityScale;

        /// <summary>
        /// Index of b2Body
        /// </summary>
        public int bodyId;

        /// <summary>
        /// b2BodyFlags
        /// </summary>
        public uint flags;

        public void Clear()
        {
            transform = new B2WorldTransform();

            center = new B2Pos();

            rotation0 = new B2Rot();
            center0 = new B2Pos();

            localCenter = new Vector2();

            force = new Vector2();
            torque = 0.0f;

            invMass = 0.0f;
            invInertia = 0.0f;

            minExtent = 0.0f;
            maxExtent = 0.0f;
            linearDamping = 0.0f;
            angularDamping = 0.0f;
            gravityScale = 0.0f;

            bodyId = 0;

            flags = 0;
        }

        public void CopyFrom(B2BodySim other)
        {
            transform = other.transform;

            center = other.center;

            rotation0 = other.rotation0;
            center0 = other.center0;

            localCenter = other.localCenter;

            force = other.force;
            torque = other.torque;

            invMass = other.invMass;
            invInertia = other.invInertia;

            minExtent = other.minExtent;
            maxExtent = other.maxExtent;
            linearDamping = other.linearDamping;
            angularDamping = other.angularDamping;
            gravityScale = other.gravityScale;

            bodyId = other.bodyId;

            flags = other.flags;
        }
    }
}
