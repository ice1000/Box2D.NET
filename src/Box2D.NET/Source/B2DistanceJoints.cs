// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;
using static Box2D.NET.B2Arrays;
using static Box2D.NET.B2Cores;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Solvers;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Worlds;
using static Box2D.NET.B2Joints;
using static Box2D.NET.B2RecWriters;


namespace Box2D.NET
{
    public static class B2DistanceJoints
    {
        /// <summary>
        /// Set the rest length of a distance joint
        /// @param jointId The id for a distance joint
        /// @param length The new distance joint length
        /// </summary>
        public static void b2DistanceJoint_SetRestLength(B2JointId jointId, float length)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(length)) == false) return;

            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetRestLength(world.recording, jointId, length);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;

            joint.length = b2ClampFloat(length, B2_LINEAR_SLOP, B2_HUGE);
            joint.impulse = 0.0f;
            joint.lowerImpulse = 0.0f;
            joint.upperImpulse = 0.0f;
        }
        /// <summary>
        /// Get the rest length of a distance joint
        /// </summary>
        public static float b2DistanceJoint_GetRestLength(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            return joint.length;
        }
        /// <summary>
        /// Enable joint limit. The limit only works if the joint spring is enabled. Otherwise the joint is rigid
        /// and the limit has no effect.
        /// </summary>
        public static void b2DistanceJoint_EnableLimit(B2JointId jointId, bool enableLimit)
        {
            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointEnableLimit(world.recording, jointId, enableLimit);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            joint.enableLimit = enableLimit;
        }
        /// <summary>
        /// Is the distance joint limit enabled?
        /// </summary>
        public static bool b2DistanceJoint_IsLimitEnabled(B2JointId jointId)
        {
            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            return joint.uj.distanceJoint.enableLimit;
        }
        /// <summary>
        /// Set the minimum and maximum length parameters of a distance joint
        /// </summary>
        public static void b2DistanceJoint_SetLimits(B2JointId jointId, float minLength, float maxLength)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(minLength)) == false) return;
            if (B2_CHECK_INPUT(b2IsValidFloat(maxLength)) == false) return;

            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetLimits(world.recording, jointId, minLength, maxLength);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;

            minLength = b2ClampFloat(minLength, B2_LINEAR_SLOP, B2_HUGE);
            maxLength = b2ClampFloat(maxLength, B2_LINEAR_SLOP, B2_HUGE);
            joint.minLength = b2MinFloat(minLength, maxLength);
            joint.maxLength = b2MaxFloat(minLength, maxLength);
        }
        /// <summary>
        /// Get the distance joint minimum length
        /// </summary>
        public static float b2DistanceJoint_GetLowerLimit(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            return joint.minLength;
        }
        /// <summary>
        /// Get the distance joint maximum length
        /// </summary>
        public static float b2DistanceJoint_GetUpperLimit(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            return joint.maxLength;
        }
        /// <summary>
        /// Get the current length of a distance joint
        /// </summary>
        public static float b2DistanceJoint_GetCurrentLength(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);

            B2World world = b2GetWorld(jointId.world0);
            B2_ASSERT(world.locked == false);
            if (world.locked)
            {
                return 0.0f;
            }

            // Relative to body A so the difference stays in float precision far from the origin
            B2WorldTransform wxfA = b2GetBodyTransform(world, @base.bodyIdA);
            B2Transform transformA = b2ToRelativeTransform(wxfA, wxfA.p);
            B2Transform transformB = b2ToRelativeTransform(b2GetBodyTransform(world, @base.bodyIdB), wxfA.p);

            Vector2 pA = b2TransformPoint(transformA, @base.localFrameA.p);
            Vector2 pB = b2TransformPoint(transformB, @base.localFrameB.p);
            Vector2 d = b2Sub(pB, pA);
            float length = b2Length(d);
            return length;
        }

        /// <summary>
        /// Enable/disable the distance joint spring. When disabled the distance joint is rigid.
        /// </summary>
        public static void b2DistanceJoint_EnableSpring(B2JointId jointId, bool enableSpring)
        {
            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointEnableSpring(world.recording, jointId, enableSpring);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            @base.uj.distanceJoint.enableSpring = enableSpring;
        }

        /// <summary>
        /// Is the distance joint spring enabled?
        /// </summary>
        public static bool b2DistanceJoint_IsSpringEnabled(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            return @base.uj.distanceJoint.enableSpring;
        }

        /// <summary>
        /// Set the force range for the spring.
        /// </summary>
        public static void b2DistanceJoint_SetSpringForceRange(B2JointId jointId, float lowerForce, float upperForce)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(lowerForce)) == false) return;
            if (B2_CHECK_INPUT(b2IsValidFloat(upperForce)) == false) return;

            B2_ASSERT(lowerForce <= upperForce);
            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetSpringForceRange(world.recording, jointId, lowerForce, upperForce);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            @base.uj.distanceJoint.lowerSpringForce = b2MinFloat(lowerForce, upperForce);
            @base.uj.distanceJoint.upperSpringForce = b2MaxFloat(lowerForce, upperForce);
        }

        /// <summary>
        /// Get the force range for the spring.
        /// </summary>
        public static void b2DistanceJoint_GetSpringForceRange(B2JointId jointId, out float lowerForce, out float upperForce)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            lowerForce = @base.uj.distanceJoint.lowerSpringForce;
            upperForce = @base.uj.distanceJoint.upperSpringForce;
        }

        /// <summary>
        /// Set the spring stiffness in Hertz
        /// </summary>
        public static void b2DistanceJoint_SetSpringHertz(B2JointId jointId, float hertz)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(hertz)) == false) return;

            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetSpringHertz(world.recording, jointId, hertz);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            @base.uj.distanceJoint.hertz = hertz;
        }
        /// <summary>
        /// Set the spring damping ratio, non-dimensional
        /// </summary>
        public static void b2DistanceJoint_SetSpringDampingRatio(B2JointId jointId, float dampingRatio)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(dampingRatio)) == false) return;

            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetSpringDampingRatio(world.recording, jointId, dampingRatio);

            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            @base.uj.distanceJoint.dampingRatio = dampingRatio;
        }
        /// <summary>
        /// Get the spring Hertz
        /// </summary>
        public static float b2DistanceJoint_GetSpringHertz(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            return joint.hertz;
        }
        /// <summary>
        /// Get the spring damping ratio
        /// </summary>
        public static float b2DistanceJoint_GetSpringDampingRatio(B2JointId jointId)
        {
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            return joint.dampingRatio;
        }

        /// <summary>
        /// Get the current spring force.
        /// </summary>
        public static float b2DistanceJoint_GetSpringForce(B2JointId jointId)
        {
            B2World world = b2GetWorld(jointId.world0);
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            if (joint.enableSpring)
            {
                return joint.impulse * world.inv_h;
            }

            return 0.0f;
        }
        /// <summary>
        /// Enable/disable the distance joint motor
        /// </summary>
        public static void b2DistanceJoint_EnableMotor(B2JointId jointId, bool enableMotor)
        {
            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointEnableMotor(world.recording, jointId, enableMotor);

            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            if (enableMotor != joint.uj.distanceJoint.enableMotor)
            {
                joint.uj.distanceJoint.enableMotor = enableMotor;
                joint.uj.distanceJoint.motorImpulse = 0.0f;
            }
        }
        /// <summary>
        /// Is the distance joint motor enabled?
        /// </summary>
        public static bool b2DistanceJoint_IsMotorEnabled(B2JointId jointId)
        {
            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            return joint.uj.distanceJoint.enableMotor;
        }
        /// <summary>
        /// Set the distance joint motor speed, usually in meters per second
        /// </summary>
        public static void b2DistanceJoint_SetTargetMotorSpeed(B2JointId jointId, float motorSpeed)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(motorSpeed)) == false) return;

            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetTargetMotorSpeed(world.recording, jointId, motorSpeed);

            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            joint.uj.distanceJoint.motorSpeed = motorSpeed;
        }
        /// <summary>
        /// Get the distance joint motor speed, usually in meters per second
        /// </summary>
        public static float b2DistanceJoint_GetTargetMotorSpeed(B2JointId jointId)
        {
            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            return joint.uj.distanceJoint.motorSpeed;
        }
        /// <summary>
        /// Get the distance joint current motor force, usually in newtons
        /// </summary>
        public static float b2DistanceJoint_GetCurrentMotorForce(B2JointId jointId)
        {
            B2World world = b2GetWorld(jointId.world0);
            B2JointSim @base = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            return world.inv_h * @base.uj.distanceJoint.motorImpulse;
        }
        /// <summary>
        /// Set the distance joint maximum motor force, usually in newtons
        /// </summary>
        public static void b2DistanceJoint_SetMaxMotorForce(B2JointId jointId, float force)
        {
            if (B2_CHECK_INPUT(b2IsValidFloat(force)) == false) return;

            B2World world = b2GetWorld(jointId.world0);
            if (world.recording != null) b2RecWrite_DistanceJointSetMaxMotorForce(world.recording, jointId, force);

            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            joint.uj.distanceJoint.maxMotorForce = force;
        }
        /// <summary>
        /// Get the distance joint maximum motor force, usually in newtons
        /// </summary>
        public static float b2DistanceJoint_GetMaxMotorForce(B2JointId jointId)
        {
            B2JointSim joint = b2GetJointSimCheckType(jointId, B2JointType.b2_distanceJoint);
            return joint.uj.distanceJoint.maxMotorForce;
        }

        internal static Vector2 b2GetDistanceJointForce(B2World world, B2JointSim @base)
        {
            ref readonly B2DistanceJoint joint = ref @base.uj.distanceJoint;

            B2WorldTransform worldTransformA = b2GetBodyTransform(world, @base.bodyIdA);
            B2Transform transformA = b2ToRelativeTransform(worldTransformA, worldTransformA.p);
            B2WorldTransform worldTransformB = b2GetBodyTransform(world, @base.bodyIdB);
            B2Transform transformB = b2ToRelativeTransform(worldTransformB, worldTransformA.p);

            Vector2 pA = b2TransformPoint(transformA, @base.localFrameA.p);
            Vector2 pB = b2TransformPoint(transformB, @base.localFrameB.p);
            Vector2 d = b2Sub(pB, pA);
            Vector2 axis = b2Normalize(d);
            float force = (joint.impulse + joint.lowerImpulse - joint.upperImpulse + joint.motorImpulse) * world.inv_h;
            return b2MulSV(force, axis);
        }

// 1-D constrained system
// m (v2 - v1) = lambda
// v2 + (beta/h) * x1 + gamma * lambda = 0, gamma has units of inverse mass.
// x2 = x1 + h * v2

// 1-D mass-damper-spring system
// m (v2 - v1) + h * d * v2 + h * k *

        /// <summary>
        /// C = norm(p2 - p1) - L
        /// u = (p2 - p1) / norm(p2 - p1)
        /// Cdot = dot(u, v2 + cross(w2, r2) - v1 - cross(w1, r1))
        /// J = [-u -cross(r1, u) u cross(r2, u)]
        /// K = J * invM * JT
        ///   = invMass1 + invI1 * cross(r1, u)^2 + invMass2 + invI2 * cross(r2, u)^2
        /// </summary>
        internal static void b2PrepareDistanceJoint(B2JointSim @base, B2StepContext context)
        {
            B2_ASSERT(@base.type == B2JointType.b2_distanceJoint);

            // chase body id to the solver set where the body lives
            int idA = @base.bodyIdA;
            int idB = @base.bodyIdB;

            B2World world = context.world;
            B2Body bodyA = b2Array_Get(ref world.bodies, idA);
            B2Body bodyB = b2Array_Get(ref world.bodies, idB);

            B2_ASSERT(bodyA.setIndex == (int)B2SolverSetType.b2_awakeSet || bodyB.setIndex == (int)B2SolverSetType.b2_awakeSet);

            B2SolverSet setA = b2Array_Get(ref world.solverSets, bodyA.setIndex);
            B2SolverSet setB = b2Array_Get(ref world.solverSets, bodyB.setIndex);

            int localIndexA = bodyA.localIndex;
            int localIndexB = bodyB.localIndex;

            ref B2BodySim bodySimA = ref b2Array_Get(ref setA.bodySims, localIndexA);
            ref B2BodySim bodySimB = ref b2Array_Get(ref setB.bodySims, localIndexB);

            float mA = bodySimA.invMass;
            float iA = bodySimA.invInertia;
            float mB = bodySimB.invMass;
            float iB = bodySimB.invInertia;

            @base.invMassA = mA;
            @base.invMassB = mB;
            @base.invIA = iA;
            @base.invIB = iB;

            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;

            joint.indexA = bodyA.setIndex == (int)B2SolverSetType.b2_awakeSet ? localIndexA : B2_NULL_INDEX;
            joint.indexB = bodyB.setIndex == (int)B2SolverSetType.b2_awakeSet ? localIndexB : B2_NULL_INDEX;

            // initial anchors in world space
            joint.anchorA = b2RotateVector(bodySimA.transform.q, b2Sub(@base.localFrameA.p, bodySimA.localCenter));
            joint.anchorB = b2RotateVector(bodySimB.transform.q, b2Sub(@base.localFrameB.p, bodySimB.localCenter));
            joint.deltaCenter = b2SubPos(bodySimB.center, bodySimA.center);

            Vector2 rA = joint.anchorA;
            Vector2 rB = joint.anchorB;
            Vector2 separation = b2Add(b2Sub(rB, rA), joint.deltaCenter);
            Vector2 axis = b2Normalize(separation);

            // compute effective mass
            float crA = b2Cross(rA, axis);
            float crB = b2Cross(rB, axis);
            float k = mA + mB + iA * crA * crA + iB * crB * crB;
            joint.axialMass = k > 0.0f ? 1.0f / k : 0.0f;

            joint.distanceSoftness = b2MakeSoft(joint.hertz, joint.dampingRatio, context.h);

            if (context.enableWarmStarting == false)
            {
                joint.impulse = 0.0f;
                joint.lowerImpulse = 0.0f;
                joint.upperImpulse = 0.0f;
                joint.motorImpulse = 0.0f;
            }
            else
            {
                bool soft = joint.enableSpring && (joint.minLength < joint.maxLength || joint.enableLimit == false);

                if (soft && (joint.hertz > 0.0f) == false)
                {
                    joint.impulse = 0.0f;
                }

                if (soft == false || joint.enableLimit == false)
                {
                    joint.lowerImpulse = 0.0f;
                    joint.upperImpulse = 0.0f;
                }

                if (soft == false || joint.enableMotor == false)
                {
                    joint.motorImpulse = 0.0f;
                }
            }
        }

        internal static void b2WarmStartDistanceJoint(B2JointSim @base, B2StepContext context)
        {
            B2_ASSERT(@base.type == B2JointType.b2_distanceJoint);

            float mA = @base.invMassA;
            float mB = @base.invMassB;
            float iA = @base.invIA;
            float iB = @base.invIB;

            // dummy state for static bodies
            B2BodyState dummyState = b2_identityBodyState;

            ref readonly B2DistanceJoint joint = ref @base.uj.distanceJoint;
            ref B2BodyState stateA = ref joint.indexA == B2_NULL_INDEX ? ref dummyState : ref context.states[joint.indexA];
            ref B2BodyState stateB = ref joint.indexB == B2_NULL_INDEX ? ref dummyState : ref context.states[joint.indexB];

            Vector2 rA = b2RotateVector(stateA.deltaRotation, joint.anchorA);
            Vector2 rB = b2RotateVector(stateB.deltaRotation, joint.anchorB);

            Vector2 ds = b2Add(b2Sub(stateB.deltaPosition, stateA.deltaPosition), b2Sub(rB, rA));
            Vector2 separation = b2Add(joint.deltaCenter, ds);
            Vector2 axis = b2Normalize(separation);

            float axialImpulse = joint.impulse + joint.lowerImpulse - joint.upperImpulse + joint.motorImpulse;
            Vector2 P = b2MulSV(axialImpulse, axis);

            if (0 != (stateA.flags & (uint)B2BodyFlags.b2_dynamicFlag))
            {
                stateA.linearVelocity = b2MulSub(stateA.linearVelocity, mA, P);
                stateA.angularVelocity -= iA * b2Cross(rA, P);
            }

            if (0 != (stateB.flags & (uint)B2BodyFlags.b2_dynamicFlag))
            {
                stateB.linearVelocity = b2MulAdd(stateB.linearVelocity, mB, P);
                stateB.angularVelocity += iB * b2Cross(rB, P);
            }
        }

        internal static void b2SolveDistanceJoint(B2JointSim @base, B2StepContext context, bool useBias)
        {
            B2_ASSERT(@base.type == B2JointType.b2_distanceJoint);

            float mA = @base.invMassA;
            float mB = @base.invMassB;
            float iA = @base.invIA;
            float iB = @base.invIB;

            // dummy state for static bodies
            B2BodyState dummyState = b2_identityBodyState;

            ref B2DistanceJoint joint = ref @base.uj.distanceJoint;
            ref B2BodyState stateA = ref joint.indexA == B2_NULL_INDEX ? ref dummyState : ref context.states[joint.indexA];
            ref B2BodyState stateB = ref joint.indexB == B2_NULL_INDEX ? ref dummyState : ref context.states[joint.indexB];

            Vector2 vA = stateA.linearVelocity;
            float wA = stateA.angularVelocity;
            Vector2 vB = stateB.linearVelocity;
            float wB = stateB.angularVelocity;

            // current anchors
            Vector2 rA = b2RotateVector(stateA.deltaRotation, joint.anchorA);
            Vector2 rB = b2RotateVector(stateB.deltaRotation, joint.anchorB);

            // current separation
            Vector2 ds = b2Add(b2Sub(stateB.deltaPosition, stateA.deltaPosition), b2Sub(rB, rA));
            Vector2 separation = b2Add(joint.deltaCenter, ds);

            float length = b2Length(separation);
            Vector2 axis = b2Normalize(separation);

            // joint is soft if
            // - spring is enabled
            // - and (joint limit is disabled or limits are not equal)
            if (joint.enableSpring && (joint.minLength < joint.maxLength || joint.enableLimit == false))
            {
                // spring
                if (joint.hertz > 0.0f)
                {
                    // Cdot = dot(u, v + cross(w, r))
                    Vector2 vr = b2Add(b2Sub(vB, vA), b2Sub(b2CrossSV(wB, rB), b2CrossSV(wA, rA)));
                    float cdot = b2Dot(axis, vr);
                    float c = length - joint.length;
                    float bias = joint.distanceSoftness.biasRate * c;

                    float m = joint.distanceSoftness.massScale * joint.axialMass;
                    float oldImpulse = joint.impulse;
                    float impulse = -m * (cdot + bias) - joint.distanceSoftness.impulseScale * oldImpulse;

                    float h = context.h;
                    joint.impulse = b2ClampFloat(joint.impulse + impulse, joint.lowerSpringForce * h, joint.upperSpringForce * h);
                    impulse = joint.impulse - oldImpulse;

                    Vector2 P = b2MulSV(impulse, axis);
                    vA = b2MulSub(vA, mA, P);
                    wA -= iA * b2Cross(rA, P);
                    vB = b2MulAdd(vB, mB, P);
                    wB += iB * b2Cross(rB, P);
                }

                if (joint.enableMotor)
                {
                    Vector2 vr = b2Add(b2Sub(vB, vA), b2Sub(b2CrossSV(wB, rB), b2CrossSV(wA, rA)));
                    float Cdot = b2Dot(axis, vr);
                    float impulse = joint.axialMass * (joint.motorSpeed - Cdot);
                    float oldImpulse = joint.motorImpulse;
                    float maxImpulse = context.h * joint.maxMotorForce;
                    joint.motorImpulse = b2ClampFloat(joint.motorImpulse + impulse, -maxImpulse, maxImpulse);
                    impulse = joint.motorImpulse - oldImpulse;

                    Vector2 P = b2MulSV(impulse, axis);
                    vA = b2MulSub(vA, mA, P);
                    wA -= iA * b2Cross(rA, P);
                    vB = b2MulAdd(vB, mB, P);
                    wB += iB * b2Cross(rB, P);
                }

                if (joint.enableLimit)
                {
                    // lower limit
                    {
                        Vector2 vr = b2Add(b2Sub(vB, vA), b2Sub(b2CrossSV(wB, rB), b2CrossSV(wA, rA)));
                        float cdot = b2Dot(axis, vr);

                        float c = length - joint.minLength;

                        float bias = 0.0f;
                        float massScale = 1.0f;
                        float impulseScale = 0.0f;
                        if (c > 0.0f)
                        {
                            // speculative
                            bias = c * context.inv_h;
                        }
                        else if (useBias)
                        {
                            bias = @base.constraintSoftness.biasRate * c;
                            massScale = @base.constraintSoftness.massScale;
                            impulseScale = @base.constraintSoftness.impulseScale;
                        }

                        float impulse = -massScale * joint.axialMass * (cdot + bias) - impulseScale * joint.lowerImpulse;
                        float newImpulse = b2MaxFloat(0.0f, joint.lowerImpulse + impulse);
                        impulse = newImpulse - joint.lowerImpulse;
                        joint.lowerImpulse = newImpulse;

                        Vector2 P = b2MulSV(impulse, axis);
                        vA = b2MulSub(vA, mA, P);
                        wA -= iA * b2Cross(rA, P);
                        vB = b2MulAdd(vB, mB, P);
                        wB += iB * b2Cross(rB, P);
                    }

                    // upper
                    {
                        Vector2 vr = b2Add(b2Sub(vA, vB), b2Sub(b2CrossSV(wA, rA), b2CrossSV(wB, rB)));
                        float Cdot = b2Dot(axis, vr);

                        float C = joint.maxLength - length;

                        float bias = 0.0f;
                        float massScale = 1.0f;
                        float impulseScale = 0.0f;
                        if (C > 0.0f)
                        {
                            // speculative
                            bias = C * context.inv_h;
                        }
                        else if (useBias)
                        {
                            bias = @base.constraintSoftness.biasRate * C;
                            massScale = @base.constraintSoftness.massScale;
                            impulseScale = @base.constraintSoftness.impulseScale;
                        }

                        float impulse = -massScale * joint.axialMass * (Cdot + bias) - impulseScale * joint.upperImpulse;
                        float newImpulse = b2MaxFloat(0.0f, joint.upperImpulse + impulse);
                        impulse = newImpulse - joint.upperImpulse;
                        joint.upperImpulse = newImpulse;

                        Vector2 P = b2MulSV(-impulse, axis);
                        vA = b2MulSub(vA, mA, P);
                        wA -= iA * b2Cross(rA, P);
                        vB = b2MulAdd(vB, mB, P);
                        wB += iB * b2Cross(rB, P);
                    }
                }
            }
            else
            {
                // rigid constraint
                Vector2 vr = b2Add(b2Sub(vB, vA), b2Sub(b2CrossSV(wB, rB), b2CrossSV(wA, rA)));
                float Cdot = b2Dot(axis, vr);

                float C = length - joint.length;

                float bias = 0.0f;
                float massScale = 1.0f;
                float impulseScale = 0.0f;
                if (useBias)
                {
                    bias = @base.constraintSoftness.biasRate * C;
                    massScale = @base.constraintSoftness.massScale;
                    impulseScale = @base.constraintSoftness.impulseScale;
                }

                float impulse = -massScale * joint.axialMass * (Cdot + bias) - impulseScale * joint.impulse;
                joint.impulse += impulse;

                Vector2 P = b2MulSV(impulse, axis);
                vA = b2MulSub(vA, mA, P);
                wA -= iA * b2Cross(rA, P);
                vB = b2MulAdd(vB, mB, P);
                wB += iB * b2Cross(rB, P);
            }

            if (0 != (stateA.flags & (uint)B2BodyFlags.b2_dynamicFlag))
            {
                stateA.linearVelocity = vA;
                stateA.angularVelocity = wA;
            }

            if (0 != (stateB.flags & (uint)B2BodyFlags.b2_dynamicFlag))
            {
                stateB.linearVelocity = vB;
                stateB.angularVelocity = wB;
            }
        }

#if FALSE
    internal static void b2DistanceJoint::Dump()
    {
    	int32 indexA = m_bodyA.m_islandIndex;
    	int32 indexB = m_bodyB.m_islandIndex;
    
    	b2Dump("  b2DistanceJointDef jd;\n");
    	b2Dump("  jd.bodyA = sims[%d];\n", indexA);
    	b2Dump("  jd.bodyB = sims[%d];\n", indexB);
    	b2Dump("  jd.collideConnected = bool(%d);\n", m_collideConnected);
    	b2Dump("  jd.localAnchorA.Set(%.9g, %.9g);\n", m_localAnchorA.x, m_localAnchorA.y);
    	b2Dump("  jd.localAnchorB.Set(%.9g, %.9g);\n", m_localAnchorB.x, m_localAnchorB.y);
    	b2Dump("  jd.length = %.9g;\n", m_length);
    	b2Dump("  jd.minLength = %.9g;\n", m_minLength);
    	b2Dump("  jd.maxLength = %.9g;\n", m_maxLength);
    	b2Dump("  jd.stiffness = %.9g;\n", m_stiffness);
    	b2Dump("  jd.damping = %.9g;\n", m_damping);
    	b2Dump("  joints[%d] = m_world.CreateJoint(&jd);\n", m_index);
    }
#endif

        internal static void b2DrawDistanceJoint(B2DebugDraw draw, B2JointSim @base, in B2WorldTransform transformA, in B2WorldTransform transformB)
        {
            B2_ASSERT(@base.type == B2JointType.b2_distanceJoint);

            ref readonly B2DistanceJoint joint = ref @base.uj.distanceJoint;

            B2Pos pA = b2TransformWorldPoint(transformA, @base.localFrameA.p);
            B2Pos pB = b2TransformWorldPoint(transformB, @base.localFrameB.p);

            Vector2 axis = b2Normalize(b2SubPos(pB, pA));

            if (joint.minLength < joint.maxLength && joint.enableLimit)
            {
                B2Pos pMin = b2OffsetPos(pA, b2MulSV(joint.minLength, axis));
                B2Pos pMax = b2OffsetPos(pA, b2MulSV(joint.maxLength, axis));
                Vector2 offset = b2MulSV(0.05f * b2GetLengthUnitsPerMeter(), b2RightPerp(axis));

                if (joint.minLength > B2_LINEAR_SLOP)
                {
                    draw.DrawLineFcn(b2OffsetPos(pMin, b2Neg(offset)), b2OffsetPos(pMin, offset), B2HexColor.b2_colorLightGreen, draw.context);
                }

                if (joint.maxLength < B2_HUGE)
                {
                    draw.DrawLineFcn(b2OffsetPos(pMax, b2Neg(offset)), b2OffsetPos(pMax, offset), B2HexColor.b2_colorRed, draw.context);
                }

                if (joint.minLength > B2_LINEAR_SLOP && joint.maxLength < B2_HUGE)
                {
                    draw.DrawLineFcn(pMin, pMax, B2HexColor.b2_colorGray, draw.context);
                }
            }

            draw.DrawLineFcn(pA, pB, B2HexColor.b2_colorWhite, draw.context);
            draw.DrawPointFcn(pA, 4.0f, B2HexColor.b2_colorWhite, draw.context);
            draw.DrawPointFcn(pB, 4.0f, B2HexColor.b2_colorWhite, draw.context);

            if (joint.hertz > 0.0f && joint.enableSpring)
            {
                B2Pos pRest = b2OffsetPos(pA, b2MulSV(joint.length, axis));
                draw.DrawPointFcn(pRest, 4.0f, B2HexColor.b2_colorBlue, draw.context);
            }
        }
    }
}
