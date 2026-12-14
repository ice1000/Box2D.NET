// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;
using static Box2D.NET.B2Mutexes;
using static Box2D.NET.B2Recordings;

namespace Box2D.NET
{
    /// <summary>
    /// One writer for every recorded API call. The argument order here must match the reads in B2RecDispatchers.
    /// Setters and creates may run on threads that each own a distinct object, so the lock is held across the
    /// whole record. Create calls append the returned id so replay can verify it.
    /// </summary>
    internal static class B2RecWriters
    {
        internal static void b2RecWrite_DestroyWorld(B2Recording rec, B2WorldId world)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DestroyWorld);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_Step(B2Recording rec, B2WorldId world, float dt, int subStepCount)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.Step);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_F32(ref rec.buffer, dt);
            b2RecW_I32(ref rec.buffer, subStepCount);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldEnableSleeping(B2Recording rec, B2WorldId world, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldEnableSleeping);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldEnableContinuous(B2Recording rec, B2WorldId world, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldEnableContinuous);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetRestitutionThreshold(B2Recording rec, B2WorldId world, float value)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetRestitutionThreshold);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_F32(ref rec.buffer, value);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetHitEventThreshold(B2Recording rec, B2WorldId world, float value)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetHitEventThreshold);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_F32(ref rec.buffer, value);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetGravity(B2Recording rec, B2WorldId world, Vector2 gravity)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetGravity);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_VEC2(ref rec.buffer, gravity);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldExplode(B2Recording rec, B2WorldId world, in B2ExplosionDef def)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldExplode);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_EXPLOSIONDEF(ref rec.buffer, def);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetContactTuning(B2Recording rec, B2WorldId world, float hertz, float dampingRatio, float pushSpeed)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetContactTuning);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecW_F32(ref rec.buffer, pushSpeed);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetContactRecycleDistance(B2Recording rec, B2WorldId world, float recycleDistance)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetContactRecycleDistance);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_F32(ref rec.buffer, recycleDistance);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetMaxLinearSpeed(B2Recording rec, B2WorldId world, float maximumLinearSpeed)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetMaxLinearSpeed);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_F32(ref rec.buffer, maximumLinearSpeed);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldEnableWarmStarting(B2Recording rec, B2WorldId world, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldEnableWarmStarting);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldRebuildStaticTree(B2Recording rec, B2WorldId world)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldRebuildStaticTree);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldSetRestitutionIterations(B2Recording rec, B2WorldId world, int iterations)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldSetRestitutionIterations);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_I32(ref rec.buffer, iterations);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WorldEnableRestitutionPropagation(B2Recording rec, B2WorldId world, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WorldEnableRestitutionPropagation);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateBody(B2Recording rec, B2WorldId world, in B2BodyDef def, B2BodyId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateBody);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_BODYDEF(ref rec.buffer, def);
            b2RecW_BODYID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DestroyBody(B2Recording rec, B2BodyId body)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DestroyBody);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetTransform(B2Recording rec, B2BodyId body, B2Pos position, B2Rot rotation)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetTransform);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_POSITION(ref rec.buffer, position);
            b2RecW_ROT(ref rec.buffer, rotation);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetLinearVelocity(B2Recording rec, B2BodyId body, Vector2 v)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetLinearVelocity);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_VEC2(ref rec.buffer, v);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetType(B2Recording rec, B2BodyId body, int type)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetType);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_I32(ref rec.buffer, type);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetName(B2Recording rec, B2BodyId body, string name)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetName);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_STR(ref rec.buffer, name);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetAngularVelocity(B2Recording rec, B2BodyId body, float w)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetAngularVelocity);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, w);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetTargetTransform(B2Recording rec, B2BodyId body, in B2WorldTransform target, float timeStep, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetTargetTransform);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_WORLDXF(ref rec.buffer, target);
            b2RecW_F32(ref rec.buffer, timeStep);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyApplyForce(B2Recording rec, B2BodyId body, Vector2 force, B2Pos point, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyApplyForce);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_VEC2(ref rec.buffer, force);
            b2RecW_POSITION(ref rec.buffer, point);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyApplyForceToCenter(B2Recording rec, B2BodyId body, Vector2 force, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyApplyForceToCenter);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_VEC2(ref rec.buffer, force);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyApplyTorque(B2Recording rec, B2BodyId body, float torque, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyApplyTorque);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, torque);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyClearForces(B2Recording rec, B2BodyId body)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyClearForces);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyApplyLinearImpulse(B2Recording rec, B2BodyId body, Vector2 impulse, B2Pos point, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyApplyLinearImpulse);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_VEC2(ref rec.buffer, impulse);
            b2RecW_POSITION(ref rec.buffer, point);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyApplyLinearImpulseToCenter(B2Recording rec, B2BodyId body, Vector2 impulse, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyApplyLinearImpulseToCenter);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_VEC2(ref rec.buffer, impulse);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyApplyAngularImpulse(B2Recording rec, B2BodyId body, float impulse, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyApplyAngularImpulse);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, impulse);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetMassData(B2Recording rec, B2BodyId body, in B2MassData massData)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetMassData);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_MASSDATA(ref rec.buffer, massData);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyUpdateMassFromShapes(B2Recording rec, B2BodyId body)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyUpdateMassFromShapes);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetLinearDamping(B2Recording rec, B2BodyId body, float damping)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetLinearDamping);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, damping);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetAngularDamping(B2Recording rec, B2BodyId body, float damping)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetAngularDamping);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, damping);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetGravityScale(B2Recording rec, B2BodyId body, float scale)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetGravityScale);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, scale);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetAwake(B2Recording rec, B2BodyId body, bool awake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetAwake);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, awake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyWakeTouching(B2Recording rec, B2BodyId body)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyWakeTouching);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyEnableSleeping(B2Recording rec, B2BodyId body, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyEnableSleeping);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetSleepThreshold(B2Recording rec, B2BodyId body, float threshold)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetSleepThreshold);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, threshold);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyDisable(B2Recording rec, B2BodyId body)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyDisable);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyEnable(B2Recording rec, B2BodyId body)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyEnable);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetFixedRotation(B2Recording rec, B2BodyId body, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetFixedRotation);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetBullet(B2Recording rec, B2BodyId body, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetBullet);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyEnableContactRecycling(B2Recording rec, B2BodyId body, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyEnableContactRecycling);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyEnableContactEvents(B2Recording rec, B2BodyId body, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyEnableContactEvents);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodyEnableHitEvents(B2Recording rec, B2BodyId body, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodyEnableHitEvents);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_BodySetSafetyFactor(B2Recording rec, B2BodyId body, float value)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.BodySetSafetyFactor);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_F32(ref rec.buffer, value);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateCircleShape(B2Recording rec, B2BodyId body, in B2ShapeDef def, in B2Circle circle, B2ShapeId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateCircleShape);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_SHAPEDEF(ref rec.buffer, def);
            b2RecW_CIRCLE(ref rec.buffer, circle);
            b2RecW_SHAPEID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateCapsuleShape(B2Recording rec, B2BodyId body, in B2ShapeDef def, in B2Capsule capsule, B2ShapeId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateCapsuleShape);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_SHAPEDEF(ref rec.buffer, def);
            b2RecW_CAPSULE(ref rec.buffer, capsule);
            b2RecW_SHAPEID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateSegmentShape(B2Recording rec, B2BodyId body, in B2ShapeDef def, in B2Segment segment, B2ShapeId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateSegmentShape);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_SHAPEDEF(ref rec.buffer, def);
            b2RecW_SEGMENT(ref rec.buffer, segment);
            b2RecW_SHAPEID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreatePolygonShape(B2Recording rec, B2BodyId body, in B2ShapeDef def, in B2Polygon polygon, B2ShapeId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreatePolygonShape);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_SHAPEDEF(ref rec.buffer, def);
            b2RecW_POLYGON(ref rec.buffer, polygon);
            b2RecW_SHAPEID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateChainSegmentShape(B2Recording rec, B2BodyId body, in B2ShapeDef def, in B2ChainSegment chainSegment, B2ShapeId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateChainSegmentShape);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_SHAPEDEF(ref rec.buffer, def);
            b2RecW_CHAINSEG(ref rec.buffer, chainSegment);
            b2RecW_SHAPEID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DestroyShape(B2Recording rec, B2ShapeId shape, bool updateBodyMass)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DestroyShape);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_BOOL(ref rec.buffer, updateBodyMass);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetDensity(B2Recording rec, B2ShapeId shape, float density, bool updateBodyMass)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetDensity);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_F32(ref rec.buffer, density);
            b2RecW_BOOL(ref rec.buffer, updateBodyMass);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetFriction(B2Recording rec, B2ShapeId shape, float friction)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetFriction);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_F32(ref rec.buffer, friction);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetRestitution(B2Recording rec, B2ShapeId shape, float restitution)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetRestitution);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_F32(ref rec.buffer, restitution);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetUserMaterial(B2Recording rec, B2ShapeId shape, ulong material)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetUserMaterial);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_U64(ref rec.buffer, material);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetSurfaceMaterial(B2Recording rec, B2ShapeId shape, in B2SurfaceMaterial material)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetSurfaceMaterial);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_MATERIAL(ref rec.buffer, material);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetFilter(B2Recording rec, B2ShapeId shape, in B2Filter filter)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetFilter);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_FILTER(ref rec.buffer, filter);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeEnableSensorEvents(B2Recording rec, B2ShapeId shape, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeEnableSensorEvents);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeEnableContactEvents(B2Recording rec, B2ShapeId shape, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeEnableContactEvents);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeEnablePreSolveEvents(B2Recording rec, B2ShapeId shape, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeEnablePreSolveEvents);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeEnableHitEvents(B2Recording rec, B2ShapeId shape, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeEnableHitEvents);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetCircle(B2Recording rec, B2ShapeId shape, in B2Circle circle)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetCircle);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_CIRCLE(ref rec.buffer, circle);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetCapsule(B2Recording rec, B2ShapeId shape, in B2Capsule capsule)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetCapsule);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_CAPSULE(ref rec.buffer, capsule);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetSegment(B2Recording rec, B2ShapeId shape, in B2Segment segment)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetSegment);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_SEGMENT(ref rec.buffer, segment);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetPolygon(B2Recording rec, B2ShapeId shape, in B2Polygon polygon)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetPolygon);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_POLYGON(ref rec.buffer, polygon);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeSetChainSegment(B2Recording rec, B2ShapeId shape, in B2ChainSegment chainSegment)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeSetChainSegment);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_CHAINSEG(ref rec.buffer, chainSegment);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeApplyWind(B2Recording rec, B2ShapeId shape, Vector2 wind, float drag, float lift, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeApplyWind);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_VEC2(ref rec.buffer, wind);
            b2RecW_F32(ref rec.buffer, drag);
            b2RecW_F32(ref rec.buffer, lift);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ShapeApplyBuoyancy(B2Recording rec, B2ShapeId shape, Vector2 waterNormal, B2Pos waterPosition, float density, Vector2 waterVelocity, float linearDrag, float angularDrag, bool wake)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ShapeApplyBuoyancy);
            b2RecW_SHAPEID(ref rec.buffer, shape);
            b2RecW_VEC2(ref rec.buffer, waterNormal);
            b2RecW_POSITION(ref rec.buffer, waterPosition);
            b2RecW_F32(ref rec.buffer, density);
            b2RecW_VEC2(ref rec.buffer, waterVelocity);
            b2RecW_F32(ref rec.buffer, linearDrag);
            b2RecW_F32(ref rec.buffer, angularDrag);
            b2RecW_BOOL(ref rec.buffer, wake);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateChain(B2Recording rec, B2BodyId body, in B2ChainDef def, B2ChainId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateChain);
            b2RecW_BODYID(ref rec.buffer, body);
            b2RecW_CHAINDEF(ref rec.buffer, def);
            b2RecW_CHAINID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DestroyChain(B2Recording rec, B2ChainId chain)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DestroyChain);
            b2RecW_CHAINID(ref rec.buffer, chain);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ChainSetSurfaceMaterial(B2Recording rec, B2ChainId chain, in B2SurfaceMaterial material, int segmentIndex)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ChainSetSurfaceMaterial);
            b2RecW_CHAINID(ref rec.buffer, chain);
            b2RecW_MATERIAL(ref rec.buffer, material);
            b2RecW_I32(ref rec.buffer, segmentIndex);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_ChainSetAllSurfaceMaterials(B2Recording rec, B2ChainId chain, in B2SurfaceMaterial material)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.ChainSetAllSurfaceMaterials);
            b2RecW_CHAINID(ref rec.buffer, chain);
            b2RecW_MATERIAL(ref rec.buffer, material);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DestroyJoint(B2Recording rec, B2JointId joint)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DestroyJoint);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointSetLocalFrameA(B2Recording rec, B2JointId joint, in B2Transform localFrame)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointSetLocalFrameA);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_XF(ref rec.buffer, localFrame);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointSetLocalFrameB(B2Recording rec, B2JointId joint, in B2Transform localFrame)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointSetLocalFrameB);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_XF(ref rec.buffer, localFrame);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointSetCollideConnected(B2Recording rec, B2JointId joint, bool shouldCollide)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointSetCollideConnected);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, shouldCollide);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointWakeBodies(B2Recording rec, B2JointId joint)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointWakeBodies);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointSetConstraintTuning(B2Recording rec, B2JointId joint, float hertz, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointSetConstraintTuning);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointSetForceThreshold(B2Recording rec, B2JointId joint, float threshold)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointSetForceThreshold);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, threshold);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_JointSetTorqueThreshold(B2Recording rec, B2JointId joint, float threshold)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.JointSetTorqueThreshold);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, threshold);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateDistanceJoint(B2Recording rec, B2WorldId world, in B2DistanceJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateDistanceJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_DISTANCEJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetRestLength(B2Recording rec, B2JointId joint, float length)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetRestLength);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, length);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointEnableSpring(B2Recording rec, B2JointId joint, bool enableSpring)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointEnableSpring);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableSpring);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetSpringForceRange(B2Recording rec, B2JointId joint, float lowerForce, float upperForce)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetSpringForceRange);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, lowerForce);
            b2RecW_F32(ref rec.buffer, upperForce);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetSpringHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetSpringHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetSpringDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetSpringDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointEnableLimit(B2Recording rec, B2JointId joint, bool enableLimit)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointEnableLimit);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableLimit);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetLimits(B2Recording rec, B2JointId joint, float minLength, float maxLength)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetLimits);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, minLength);
            b2RecW_F32(ref rec.buffer, maxLength);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointEnableMotor(B2Recording rec, B2JointId joint, bool enableMotor)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointEnableMotor);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableMotor);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetTargetMotorSpeed(B2Recording rec, B2JointId joint, float motorSpeed)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetTargetMotorSpeed);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, motorSpeed);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_DistanceJointSetMaxMotorForce(B2Recording rec, B2JointId joint, float force)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.DistanceJointSetMaxMotorForce);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, force);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateFilterJoint(B2Recording rec, B2WorldId world, in B2FilterJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateFilterJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_FILTERJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateMotorJoint(B2Recording rec, B2WorldId world, in B2MotorJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateMotorJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_MOTORJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetLinearVelocity(B2Recording rec, B2JointId joint, Vector2 velocity)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetLinearVelocity);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_VEC2(ref rec.buffer, velocity);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetAngularVelocity(B2Recording rec, B2JointId joint, float velocity)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetAngularVelocity);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, velocity);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetMaxVelocityForce(B2Recording rec, B2JointId joint, float maxForce)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetMaxVelocityForce);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, maxForce);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetMaxVelocityTorque(B2Recording rec, B2JointId joint, float maxTorque)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetMaxVelocityTorque);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, maxTorque);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetLinearHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetLinearHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetLinearDampingRatio(B2Recording rec, B2JointId joint, float damping)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetLinearDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, damping);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetAngularHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetAngularHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetAngularDampingRatio(B2Recording rec, B2JointId joint, float damping)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetAngularDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, damping);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetMaxSpringForce(B2Recording rec, B2JointId joint, float maxForce)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetMaxSpringForce);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, maxForce);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotorJointSetMaxSpringTorque(B2Recording rec, B2JointId joint, float maxTorque)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotorJointSetMaxSpringTorque);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, maxTorque);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateMoverJoint(B2Recording rec, B2WorldId world, in B2MoverJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateMoverJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_MOVERJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MoverJointSetLinearVelocity(B2Recording rec, B2JointId joint, Vector2 velocity)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MoverJointSetLinearVelocity);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_VEC2(ref rec.buffer, velocity);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MoverJointSetMaxVelocityForce(B2Recording rec, B2JointId joint, Vector2 maxForce)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MoverJointSetMaxVelocityForce);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_VEC2(ref rec.buffer, maxForce);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreatePogoJoint(B2Recording rec, B2WorldId world, in B2PogoJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreatePogoJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_POGOJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PogoJointSetRestLength(B2Recording rec, B2JointId joint, float length)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PogoJointSetRestLength);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, length);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PogoJointSetSpringHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PogoJointSetSpringHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PogoJointSetSpringDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PogoJointSetSpringDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreatePrismaticJoint(B2Recording rec, B2WorldId world, in B2PrismaticJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreatePrismaticJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_PRISMATICJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointEnableSpring(B2Recording rec, B2JointId joint, bool enableSpring)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointEnableSpring);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableSpring);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointSetSpringHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointSetSpringHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointSetSpringDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointSetSpringDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointSetTargetTranslation(B2Recording rec, B2JointId joint, float translation)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointSetTargetTranslation);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, translation);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointEnableLimit(B2Recording rec, B2JointId joint, bool enableLimit)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointEnableLimit);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableLimit);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointSetLimits(B2Recording rec, B2JointId joint, float lower, float upper)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointSetLimits);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, lower);
            b2RecW_F32(ref rec.buffer, upper);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointEnableMotor(B2Recording rec, B2JointId joint, bool enableMotor)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointEnableMotor);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableMotor);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointSetTargetMotorSpeed(B2Recording rec, B2JointId joint, float motorSpeed)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointSetTargetMotorSpeed);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, motorSpeed);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_PrismaticJointSetMaxMotorForce(B2Recording rec, B2JointId joint, float force)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.PrismaticJointSetMaxMotorForce);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, force);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateRevoluteJoint(B2Recording rec, B2WorldId world, in B2RevoluteJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateRevoluteJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_REVOLUTEJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointEnableSpring(B2Recording rec, B2JointId joint, bool enableSpring)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointEnableSpring);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableSpring);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetSpringHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetSpringHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetSpringDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetSpringDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetTargetAngle(B2Recording rec, B2JointId joint, float angle)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetTargetAngle);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, angle);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointEnableLimit(B2Recording rec, B2JointId joint, bool enableLimit)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointEnableLimit);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableLimit);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetLimits(B2Recording rec, B2JointId joint, float lower, float upper)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetLimits);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, lower);
            b2RecW_F32(ref rec.buffer, upper);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointEnableMotor(B2Recording rec, B2JointId joint, bool enableMotor)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointEnableMotor);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableMotor);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetTargetMotorSpeed(B2Recording rec, B2JointId joint, float motorSpeed)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetTargetMotorSpeed);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, motorSpeed);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetMaxMotorTorque(B2Recording rec, B2JointId joint, float torque)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetMaxMotorTorque);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, torque);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateWeldJoint(B2Recording rec, B2WorldId world, in B2WeldJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateWeldJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_WELDJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WeldJointSetLinearHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WeldJointSetLinearHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WeldJointSetLinearDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WeldJointSetLinearDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WeldJointSetAngularHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WeldJointSetAngularHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WeldJointSetAngularDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WeldJointSetAngularDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateWheelJoint(B2Recording rec, B2WorldId world, in B2WheelJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateWheelJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_WHEELJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointEnableSpring(B2Recording rec, B2JointId joint, bool enableSpring)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointEnableSpring);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableSpring);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointSetSpringHertz(B2Recording rec, B2JointId joint, float hertz)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointSetSpringHertz);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, hertz);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointSetSpringDampingRatio(B2Recording rec, B2JointId joint, float dampingRatio)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointSetSpringDampingRatio);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, dampingRatio);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointEnableLimit(B2Recording rec, B2JointId joint, bool enableLimit)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointEnableLimit);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableLimit);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointSetLimits(B2Recording rec, B2JointId joint, float lower, float upper)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointSetLimits);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, lower);
            b2RecW_F32(ref rec.buffer, upper);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointEnableMotor(B2Recording rec, B2JointId joint, bool enableMotor)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointEnableMotor);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_BOOL(ref rec.buffer, enableMotor);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointSetTargetMotorSpeed(B2Recording rec, B2JointId joint, float motorSpeed)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointSetTargetMotorSpeed);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, motorSpeed);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_WheelJointSetMaxMotorTorque(B2Recording rec, B2JointId joint, float torque)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.WheelJointSetMaxMotorTorque);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, torque);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_CreateMotionLockJoint(B2Recording rec, B2WorldId world, in B2MotionLockJointDef def, B2JointId id)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.CreateMotionLockJoint);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_MOTIONLOCKJOINTDEF(ref rec.buffer, def);
            b2RecW_JOINTID(ref rec.buffer, id);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_MotionLockJointEnableLinearLock(B2Recording rec, B2JointId joint, int axis, bool flag)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.MotionLockJointEnableLinearLock);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_I32(ref rec.buffer, axis);
            b2RecW_BOOL(ref rec.buffer, flag);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RevoluteJointSetMaxSpringTorque(B2Recording rec, B2JointId joint, float torque)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RevoluteJointSetMaxSpringTorque);
            b2RecW_JOINTID(ref rec.buffer, joint);
            b2RecW_F32(ref rec.buffer, torque);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_StateHash(B2Recording rec, B2WorldId world, ulong hash)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.StateHash);
            b2RecW_WORLDID(ref rec.buffer, world);
            b2RecW_U64(ref rec.buffer, hash);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        internal static void b2RecWrite_RecordingBounds(B2Recording rec, in B2AABB bounds)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, B2RecOp.RecordingBounds);
            b2RecW_AABB(ref rec.buffer, bounds);
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }
    }
}
