// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using Box2D.NET.Shared;
using NUnit.Framework;
using static Box2D.NET.B2AABBs;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2Distances;
using static Box2D.NET.B2DistanceJoints;
using static Box2D.NET.B2Geometries;
using static Box2D.NET.B2Ids;
using static Box2D.NET.B2Joints;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2MotionLockJoints;
using static Box2D.NET.B2MotorJoints;
using static Box2D.NET.B2MoverJoints;
using static Box2D.NET.B2PogoJoints;
using static Box2D.NET.B2PrismaticJoints;
using static Box2D.NET.B2Recordings;
using static Box2D.NET.B2Replays;
using static Box2D.NET.B2RevoluteJoints;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2Snapshots;
using static Box2D.NET.B2Types;
using static Box2D.NET.B2WeldJoints;
using static Box2D.NET.B2WheelJoints;
using static Box2D.NET.B2Worlds;
using static Box2D.NET.Shared.Benchmarks;

namespace Box2D.NET.Test;

// Port of upstream test_recording.c
public class B2RecordingTest
{
    private static readonly string s_recPath = Path.Combine(Path.GetTempPath(), "b2_recording_test.b2rec");

    // Query callbacks used by RecordingTest
    private static int s_overlapCount = 0;

    private static bool s_overlapFcn(B2ShapeId id, object ctx)
    {
        s_overlapCount++;
        return true;
    }

    private static float s_closestCastFcn(B2ShapeId id, B2Pos point, Vector2 normal, float fraction, ref object ctx)
    {
        return fraction;
    }

    private static float s_allHitsCastFcn(B2ShapeId id, B2Pos point, Vector2 normal, float fraction, ref object ctx)
    {
        return fraction;
    }

    private static bool s_planeFcn(B2ShapeId id, ref B2PlaneResult plane, object ctx)
    {
        return true;
    }

    // Counting draw callbacks for the headless draw-path exercise
    private static int s_drawCount;

    private static void s_DrawLine(in B2Pos p1, in B2Pos p2, B2HexColor c, object ctx)
    {
        s_drawCount += 1;
    }

    private static void s_DrawPoint(in B2Pos p, float size, B2HexColor c, object ctx)
    {
        s_drawCount += 1;
    }

    private static void s_DrawPoly(in B2WorldTransform xf, ReadOnlySpan<Vector2> v, int n, B2HexColor c, object ctx)
    {
        s_drawCount += 1;
    }

    private static void s_DrawCapsule(in B2Pos p1, in B2Pos p2, float r, B2HexColor c, object ctx)
    {
        s_drawCount += 1;
    }

    // Issue all 9 spatial query types against worldId. groundShapeId and a known position
    // are used for the shape-level queries. Half the queries use a nonzero origin with the
    // geometry shifted to compensate, so the origin wire args and the per shape re-centering
    // are exercised rather than passing vacuously at zero.
    private static void IssueAllQueries(B2WorldId worldId, B2ShapeId groundShapeId)
    {
        B2QueryFilter filter = b2DefaultQueryFilter();

        Vector2 baseOffset = new Vector2(3.0f, -2.0f);
        B2Pos origin = b2ToPos(baseOffset);

        // OverlapAABB, box shifted so base + aabb covers the same world region as before
        B2AABB aabb = new B2AABB(new Vector2(-5.0f - baseOffset.X, -15.0f - baseOffset.Y), new Vector2(5.0f - baseOffset.X, 5.0f - baseOffset.Y));
        b2World_OverlapAABB(worldId, origin, aabb, filter, s_overlapFcn, null);

        // OverlapShape (small box proxy) at zero origin
        B2ShapeProxy proxy = b2MakeProxy(new Vector2[] { new Vector2(-0.5f, -0.5f), new Vector2(0.5f, -0.5f), new Vector2(0.5f, 0.5f), new Vector2(-0.5f, 0.5f) }, 4, 0.0f);
        b2World_OverlapShape(worldId, b2Pos_zero, ref proxy, filter, s_overlapFcn, null);

        // CastRay (all hits)
        B2Pos rayOrigin = new B2Pos(0.0f, 10.0f);
        Vector2 rayDir = new Vector2(0.0f, -20.0f);
        b2World_CastRay<object>(worldId, rayOrigin, rayDir, filter, s_allHitsCastFcn, null);

        // CastRayClosest
        b2World_CastRayClosest(worldId, rayOrigin, rayDir, filter);

        // CastShape (circle proxy), cast from the nonzero base
        B2ShapeProxy circProxy = b2MakeProxy(new Vector2[] { new Vector2(-baseOffset.X, -baseOffset.Y) }, 1, 0.3f);
        b2World_CastShape<object>(worldId, origin, ref circProxy, rayDir, filter, s_closestCastFcn, null);

        // CollideMover (capsule with radius > 2*B2_LINEAR_SLOP), mover relative to the base
        B2Capsule moverCap = new B2Capsule(new Vector2(-0.3f - baseOffset.X, -baseOffset.Y), new Vector2(0.3f - baseOffset.X, -baseOffset.Y), 0.5f);
        b2World_CollideMover(worldId, origin, moverCap, filter, s_planeFcn, null);

        // CastMover
        Vector2 moverTranslation = new Vector2(0.0f, -5.0f);
        b2World_CastMover(worldId, origin, moverCap, moverTranslation, filter);

        // Shape queries are not recorded, they run here to show they leave the replay unaffected

        // Shape_TestPoint: test inside (0,0 local, well inside the r=10 ground circle at y=-10)
        // and outside
        b2Shape_TestPoint(groundShapeId, new B2Pos(0.0f, -10.0f)); // inside center of ground
        b2Shape_TestPoint(groundShapeId, new B2Pos(0.0f, 100.0f)); // outside

        // Shape_RayCast against the ground shape, ray starting above the ground
        B2Pos rayStart = b2OffsetPos(origin, new Vector2(-baseOffset.X, 5.0f - baseOffset.Y));
        b2Shape_CastRay(groundShapeId, rayStart, new Vector2(0.0f, -20.0f));
    }

    // Safety factor of the named body in a replay world, or -1 if the body is not in the list
    private static float ReplaySafetyFactor(B2Replay player, string name)
    {
        int count = b2Replay_GetBodyCount(player);
        for (int i = 0; i < count; ++i)
        {
            B2BodyId bodyId = b2Replay_GetBodyId(player, i);
            if (b2Body_IsValid(bodyId) && b2Body_GetName(bodyId) == name)
            {
                return b2Body_GetSafetyFactor(bodyId);
            }
        }

        return -1.0f;
    }

    [Test]
    public void RecordingTest()
    {
        // Record a session

        B2WorldDef worldDef = b2DefaultWorldDef();
        worldDef.gravity = new Vector2(0.0f, -10.0f);
        worldDef.workerCount = 1;

        B2WorldId worldId = b2CreateWorld(worldDef);
        Assert.That(b2World_IsValid(worldId));

        // Record from before the first step so the whole session is captured
        B2Recording rec = b2CreateRecording(0);
        b2World_StartRecording(worldId, rec);

        // Static ground body with a circle shape
        B2BodyDef groundDef = b2DefaultBodyDef();
        groundDef.position = new B2Pos(0.0f, -10.0f);
        B2BodyId groundId = b2CreateBody(worldId, groundDef);
        Assert.That(b2Body_IsValid(groundId));

        B2ShapeDef groundShapeDef = b2DefaultShapeDef();
        B2Circle groundCircle = new B2Circle(new Vector2(0.0f, 0.0f), 10.0f);
        B2ShapeId groundShapeId = b2CreateCircleShape(groundId, groundShapeDef, groundCircle);
        Assert.That(b2Shape_IsValid(groundShapeId));

        // Dynamic body with a circle shape. The name is intentionally longer than B2_NAME_LENGTH so
        // replay exercises the over-length name path in the body def reader.
        B2BodyDef bodyDef = b2DefaultBodyDef();
        bodyDef.type = B2BodyType.b2_dynamicBody;
        bodyDef.position = new B2Pos(0.0f, 4.0f);
        bodyDef.name = "testBodyWithLongName";
        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
        Assert.That(b2Body_IsValid(bodyId));

        B2ShapeDef shapeDef = b2DefaultShapeDef();
        shapeDef.density = 1.0f;
        B2Circle circle = new B2Circle(new Vector2(0.0f, 0.0f), 0.5f);
        B2ShapeId shapeId = b2CreateCircleShape(bodyId, shapeDef, circle);
        Assert.That(b2Shape_IsValid(shapeId));

        // Polygon shape on the dynamic body
        B2Polygon box = b2MakeBox(0.25f, 0.25f);
        B2ShapeDef boxDef = b2DefaultShapeDef();
        boxDef.density = 2.0f;
        B2ShapeId boxShapeId = b2CreatePolygonShape(bodyId, boxDef, box);
        Assert.That(b2Shape_IsValid(boxShapeId));

        // Capsule on a second dynamic body
        B2BodyDef capsuleBodyDef = b2DefaultBodyDef();
        capsuleBodyDef.type = B2BodyType.b2_dynamicBody;
        capsuleBodyDef.position = new B2Pos(2.0f, 6.0f);
        B2BodyId capsuleBodyId = b2CreateBody(worldId, capsuleBodyDef);
        B2Capsule capsule = new B2Capsule(new Vector2(-0.5f, 0.0f), new Vector2(0.5f, 0.0f), 0.25f);
        B2ShapeDef capsuleDef = b2DefaultShapeDef();
        capsuleDef.density = 1.0f;
        B2ShapeId capsuleShapeId = b2CreateCapsuleShape(capsuleBodyId, capsuleDef, capsule);
        Assert.That(b2Shape_IsValid(capsuleShapeId));

        // Static segment extending the ground
        B2Segment segment = new B2Segment(new Vector2(-20.0f, 0.0f), new Vector2(20.0f, 0.0f));
        B2ShapeDef segmentDef = b2DefaultShapeDef();
        B2ShapeId segmentShapeId = b2CreateSegmentShape(groundId, segmentDef, segment);
        Assert.That(b2Shape_IsValid(segmentShapeId));

        // Chain segment shape on the ground
        B2ChainSegment chainSeg = new B2ChainSegment { ghost1 = new Vector2(-2.0f, 1.0f), segment = new B2Segment(new Vector2(-1.0f, 1.0f), new Vector2(1.0f, 1.0f)), ghost2 = new Vector2(2.0f, 1.0f), chainId = -1 };
        B2ShapeId chainSegShapeId = b2CreateChainSegmentShape(groundId, segmentDef, chainSeg);
        Assert.That(b2Shape_IsValid(chainSegShapeId));

        // Exercise the recorded shape mutators
        b2Shape_SetFriction(boxShapeId, 0.3f);
        b2Shape_SetRestitution(capsuleShapeId, 0.5f);
        b2Shape_SetDensity(boxShapeId, 3.0f, true);
        b2Shape_SetUserMaterial(boxShapeId, 0x1234u);
        B2SurfaceMaterial surface = b2DefaultSurfaceMaterial();
        surface.friction = 0.7f;
        surface.restitution = 0.1f;
        b2Shape_SetSurfaceMaterial(capsuleShapeId, surface);
        B2Filter filter = b2DefaultFilter();
        filter.categoryBits = 0x2;
        b2Shape_SetFilter(boxShapeId, filter);
        b2Shape_EnableContactEvents(capsuleShapeId, true);
        b2Shape_EnableSensorEvents(capsuleShapeId, true);
        b2Shape_EnableHitEvents(boxShapeId, true);
        b2Shape_EnablePreSolveEvents(boxShapeId, true);

        // Change geometry in place
        B2Circle newCircle = new B2Circle(new Vector2(0.0f, 0.0f), 0.4f);
        b2Shape_SetCircle(shapeId, newCircle);

        // Throwaway shape to exercise DestroyShape
        B2Circle tmpCircle = new B2Circle(new Vector2(0.0f, 0.0f), 0.1f);
        B2ShapeId tmpShapeId = b2CreateCircleShape(capsuleBodyId, capsuleDef, tmpCircle);
        b2DestroyShape(tmpShapeId, true);

        // A kinematic body to exercise SetType and SetTargetTransform
        B2BodyDef kinematicDef = b2DefaultBodyDef();
        kinematicDef.type = B2BodyType.b2_kinematicBody;
        kinematicDef.position = new B2Pos(-3.0f, 5.0f);
        B2BodyId kinematicId = b2CreateBody(worldId, kinematicDef);
        B2ShapeDef kinematicShapeDef = b2DefaultShapeDef();
        B2Circle kinematicCircle = new B2Circle(new Vector2(0.0f, 0.0f), 0.3f);
        b2CreateCircleShape(kinematicId, kinematicShapeDef, kinematicCircle);

        // A body to exercise Disable/Enable
        B2BodyDef disableDef = b2DefaultBodyDef();
        disableDef.type = B2BodyType.b2_dynamicBody;
        disableDef.position = new B2Pos(5.0f, 5.0f);
        disableDef.name = "dropBody";
        B2BodyId disableId = b2CreateBody(worldId, disableDef);
        B2Circle disableCircle = new B2Circle(new Vector2(0.0f, 0.0f), 0.3f);
        b2CreateCircleShape(disableId, shapeDef, disableCircle);

        // A body that falls fast enough to stay on the continuous path for the whole session. The
        // non-default factor is what proves the widened body def payload round-trips, since every
        // other body records the default. Named so the replay check can find it.
        B2BodyDef fastDef = b2DefaultBodyDef();
        fastDef.type = B2BodyType.b2_dynamicBody;
        fastDef.position = new B2Pos(-14.0f, 30.0f);
        fastDef.linearVelocity = new Vector2(0.0f, -8.0f);
        fastDef.safetyFactor = 0.1f;
        fastDef.name = "fastBody";
        B2BodyId fastId = b2CreateBody(worldId, fastDef);
        Assert.That(b2Body_GetSafetyFactor(fastId) == 0.1f);
        B2Polygon fastBox = b2MakeSquare(0.5f);
        b2CreatePolygonShape(fastId, shapeDef, fastBox);

        // Exercise the recorded body mutators
        b2Body_SetTransform(bodyId, new B2Pos(1.0f, 5.0f), b2Rot_identity);
        b2Body_SetLinearVelocity(bodyId, new Vector2(0.5f, 0.0f));
        b2Body_SetAngularVelocity(bodyId, 0.25f);
        b2Body_SetName(bodyId, "renamedBody");
        b2Body_SetLinearDamping(bodyId, 0.1f);
        b2Body_SetAngularDamping(bodyId, 0.05f);
        b2Body_SetGravityScale(bodyId, 0.9f);
        b2Body_SetSleepThreshold(bodyId, 0.02f);
        b2Body_SetSafetyFactor(disableId, 0.25f);
        b2Body_EnableSleeping(bodyId, false);
        b2Body_SetBullet(bodyId, true);
        b2Body_EnableContactRecycling(bodyId, false);
        b2Body_EnableContactEvents(bodyId, true);
        b2Body_EnableHitEvents(bodyId, true);
        b2Body_SetFixedRotation(bodyId, true);
        B2MassData md = new B2MassData(2.0f, new Vector2(0.0f, 0.0f), 0.5f);
        b2Body_SetMassData(bodyId, md);
        b2Body_UpdateMassFromShapes(bodyId);
        b2Body_SetType(capsuleBodyId, B2BodyType.b2_kinematicBody);
        b2Body_SetType(capsuleBodyId, B2BodyType.b2_dynamicBody);
        b2Body_SetTargetTransform(kinematicId, new B2WorldTransform(new B2Pos(-2.0f, 5.0f), b2Rot_identity), 1.0f / 60.0f, true);
        b2Body_Disable(disableId);
        b2Body_Enable(disableId);
        b2Body_SetAwake(bodyId, true);
        b2Body_WakeTouching(bodyId);

        // Per-step forces and impulses applied before the first step
        b2Body_ApplyForce(bodyId, new Vector2(0.0f, 50.0f), new B2Pos(1.0f, 5.0f), true);
        b2Body_ApplyForceToCenter(bodyId, new Vector2(5.0f, 0.0f), true);
        b2Body_ApplyTorque(bodyId, 1.0f, true);
        b2Body_ApplyLinearImpulse(bodyId, new Vector2(0.1f, 0.0f), new B2Pos(1.0f, 5.0f), true);
        b2Body_ApplyLinearImpulseToCenter(bodyId, new Vector2(0.0f, 0.1f), true);
        b2Body_ApplyAngularImpulse(bodyId, 0.05f, true);

        // Chain shape on a static body, plus a material change and a throwaway chain destroyed
        B2BodyDef chainBodyDef = b2DefaultBodyDef();
        chainBodyDef.position = new B2Pos(0.0f, -2.0f);
        B2BodyId chainBodyId = b2CreateBody(worldId, chainBodyDef);
        Vector2[] chainPoints = { new Vector2(-8.0f, 0.0f), new Vector2(-4.0f, 0.0f), new Vector2(0.0f, 0.0f), new Vector2(4.0f, 0.0f), new Vector2(8.0f, 0.0f), new Vector2(8.0f, 4.0f) };
        B2SurfaceMaterial[] chainMats = { b2DefaultSurfaceMaterial() };
        B2ChainDef chainDef = b2DefaultChainDef();
        chainDef.points = chainPoints;
        chainDef.pointCount = 6;
        chainDef.ghost1 = new Vector2(-12.0f, 0.0f);
        chainDef.ghost2 = new Vector2(8.0f, 8.0f);
        chainDef.materials = chainMats;
        chainDef.materialCount = 1;
        chainDef.isLoop = false;
        B2ChainId chainId = b2CreateChain(chainBodyId, chainDef);
        Assert.That(b2Chain_IsValid(chainId));

        B2SurfaceMaterial chainSurface = b2DefaultSurfaceMaterial();
        chainSurface.friction = 0.4f;
        b2Chain_SetAllSurfaceMaterials(chainId, chainSurface);

        // Leave one segment different from the broadcast so both opcodes are observable
        chainSurface.friction = 0.7f;
        b2Chain_SetSurfaceMaterial(chainId, chainSurface, 3);

        B2ChainId tmpChainId = b2CreateChain(chainBodyId, chainDef);
        b2DestroyChain(tmpChainId);

        // Joints: a row of dynamic bodies connected by each joint type
        B2BodyId[] jb = new B2BodyId[8];
        for (int i = 0; i < 8; ++i)
        {
            B2BodyDef jbd = b2DefaultBodyDef();
            jbd.type = B2BodyType.b2_dynamicBody;
            jbd.position = new B2Pos(-7.0f + (float)i, 8.0f);
            jb[i] = b2CreateBody(worldId, jbd);
            B2Circle jc = new B2Circle(new Vector2(0.0f, 0.0f), 0.25f);
            b2CreateCircleShape(jb[i], shapeDef, jc);
        }

        // Revolute joint with full setter coverage and the generic mutators
        B2RevoluteJointDef revDef = b2DefaultRevoluteJointDef();
        revDef.@base.bodyIdA = jb[0];
        revDef.@base.bodyIdB = jb[1];
        revDef.@base.localFrameA.p = new Vector2(0.5f, 0.0f);
        revDef.@base.localFrameB.p = new Vector2(-0.5f, 0.0f);
        revDef.maxSpringTorque = 20.0f;
        B2JointId revId = b2CreateRevoluteJoint(worldId, revDef);
        Assert.That(b2Joint_IsValid(revId));
        b2RevoluteJoint_EnableLimit(revId, true);
        b2RevoluteJoint_SetLimits(revId, -1.0f, 1.0f);
        b2RevoluteJoint_EnableMotor(revId, true);
        b2RevoluteJoint_SetTargetMotorSpeed(revId, 0.5f);
        b2RevoluteJoint_SetMaxMotorTorque(revId, 10.0f);
        b2RevoluteJoint_EnableSpring(revId, true);
        b2RevoluteJoint_SetSpringHertz(revId, 2.0f);
        b2RevoluteJoint_SetSpringDampingRatio(revId, 0.5f);
        b2RevoluteJoint_SetTargetAngle(revId, 0.25f);
        b2RevoluteJoint_SetMaxSpringTorque(revId, 5.0f);
        b2Joint_SetLocalFrameA(revId, new B2Transform(new Vector2(0.5f, 0.0f), b2Rot_identity));
        b2Joint_SetLocalFrameB(revId, new B2Transform(new Vector2(-0.5f, 0.0f), b2Rot_identity));
        b2Joint_SetConstraintTuning(revId, 60.0f, 2.0f);
        b2Joint_SetForceThreshold(revId, 100.0f);
        b2Joint_SetTorqueThreshold(revId, 50.0f);
        b2Joint_SetCollideConnected(revId, false);
        b2Joint_WakeBodies(revId);

        // Distance joint
        B2DistanceJointDef distDef = b2DefaultDistanceJointDef();
        distDef.@base.bodyIdA = jb[1];
        distDef.@base.bodyIdB = jb[2];
        distDef.length = 1.0f;
        B2JointId distId = b2CreateDistanceJoint(worldId, distDef);
        b2DistanceJoint_SetRestLength(distId, 1.2f);
        b2DistanceJoint_EnableSpring(distId, true);
        b2DistanceJoint_SetSpringHertz(distId, 3.0f);
        b2DistanceJoint_SetSpringDampingRatio(distId, 0.4f);
        b2DistanceJoint_SetSpringForceRange(distId, -50.0f, 50.0f);
        b2DistanceJoint_EnableLimit(distId, true);
        b2DistanceJoint_SetLimits(distId, 0.5f, 2.0f);
        b2DistanceJoint_EnableMotor(distId, true);
        b2DistanceJoint_SetTargetMotorSpeed(distId, 0.3f);
        b2DistanceJoint_SetMaxMotorForce(distId, 5.0f);

        // Prismatic joint
        B2PrismaticJointDef prisDef = b2DefaultPrismaticJointDef();
        prisDef.@base.bodyIdA = jb[2];
        prisDef.@base.bodyIdB = jb[3];
        B2JointId prisId = b2CreatePrismaticJoint(worldId, prisDef);
        b2PrismaticJoint_EnableSpring(prisId, true);
        b2PrismaticJoint_SetSpringHertz(prisId, 2.0f);
        b2PrismaticJoint_SetSpringDampingRatio(prisId, 0.5f);
        b2PrismaticJoint_SetTargetTranslation(prisId, 0.1f);
        b2PrismaticJoint_EnableLimit(prisId, true);
        b2PrismaticJoint_SetLimits(prisId, -1.0f, 1.0f);
        b2PrismaticJoint_EnableMotor(prisId, true);
        b2PrismaticJoint_SetTargetMotorSpeed(prisId, 0.2f);
        b2PrismaticJoint_SetMaxMotorForce(prisId, 8.0f);

        // Wheel joint
        B2WheelJointDef wheelDef = b2DefaultWheelJointDef();
        wheelDef.@base.bodyIdA = jb[3];
        wheelDef.@base.bodyIdB = jb[4];
        B2JointId wheelId = b2CreateWheelJoint(worldId, wheelDef);
        b2WheelJoint_EnableSpring(wheelId, true);
        b2WheelJoint_SetSpringHertz(wheelId, 4.0f);
        b2WheelJoint_SetSpringDampingRatio(wheelId, 0.7f);
        b2WheelJoint_EnableLimit(wheelId, true);
        b2WheelJoint_SetLimits(wheelId, -0.5f, 0.5f);
        b2WheelJoint_EnableMotor(wheelId, true);
        b2WheelJoint_SetTargetMotorSpeed(wheelId, 1.0f);
        b2WheelJoint_SetMaxMotorTorque(wheelId, 6.0f);

        // Weld joint
        B2WeldJointDef weldDef = b2DefaultWeldJointDef();
        weldDef.@base.bodyIdA = jb[4];
        weldDef.@base.bodyIdB = jb[5];
        B2JointId weldId = b2CreateWeldJoint(worldId, weldDef);
        b2WeldJoint_SetLinearHertz(weldId, 5.0f);
        b2WeldJoint_SetLinearDampingRatio(weldId, 0.6f);
        b2WeldJoint_SetAngularHertz(weldId, 5.0f);
        b2WeldJoint_SetAngularDampingRatio(weldId, 0.6f);

        B2MotionLockJointDef motionLockDef = b2DefaultMotionLockJointDef();
        motionLockDef.@base.bodyIdA = groundId;
        motionLockDef.@base.bodyIdB = jb[0];
        motionLockDef.lockLinearY = true;
        B2JointId motionLockId = b2CreateMotionLockJoint(worldId, motionLockDef);
        b2MotionLockJoint_EnableLinearLock(motionLockId, 0, true);
        b2MotionLockJoint_EnableLinearLock(motionLockId, 0, false);

        // Motor joint
        B2MotorJointDef motorDef = b2DefaultMotorJointDef();
        motorDef.@base.bodyIdA = jb[5];
        motorDef.@base.bodyIdB = jb[6];
        B2JointId motorId = b2CreateMotorJoint(worldId, motorDef);
        b2MotorJoint_SetLinearVelocity(motorId, new Vector2(0.1f, 0.0f));
        b2MotorJoint_SetAngularVelocity(motorId, 0.2f);
        b2MotorJoint_SetMaxVelocityForce(motorId, 10.0f);
        b2MotorJoint_SetMaxVelocityTorque(motorId, 10.0f);
        b2MotorJoint_SetLinearHertz(motorId, 2.0f);
        b2MotorJoint_SetLinearDampingRatio(motorId, 0.5f);
        b2MotorJoint_SetAngularHertz(motorId, 2.0f);
        b2MotorJoint_SetAngularDampingRatio(motorId, 0.5f);
        b2MotorJoint_SetMaxSpringForce(motorId, 20.0f);
        b2MotorJoint_SetMaxSpringTorque(motorId, 20.0f);

        // Filter joint, plus a throwaway joint to exercise DestroyJoint
        B2FilterJointDef filterDef = b2DefaultFilterJointDef();
        filterDef.@base.bodyIdA = jb[6];
        filterDef.@base.bodyIdB = jb[7];
        B2JointId filterId = b2CreateFilterJoint(worldId, filterDef);
        Assert.That(b2Joint_IsValid(filterId));

        B2DistanceJointDef tmpJointDef = b2DefaultDistanceJointDef();
        tmpJointDef.@base.bodyIdA = jb[0];
        tmpJointDef.@base.bodyIdB = jb[7];
        tmpJointDef.length = 5.0f;
        B2JointId tmpJointId = b2CreateDistanceJoint(worldId, tmpJointDef);
        b2DestroyJoint(tmpJointId);

        // Not upstream. Operations that the upstream test leaves out
        {
            B2BodyDef extraDef = b2DefaultBodyDef();
            extraDef.position = new B2Pos(15.0f, 8.0f);
            B2BodyId extraA = b2CreateBody(worldId, extraDef);
            extraDef.type = B2BodyType.b2_dynamicBody;
            extraDef.position = new B2Pos(16.0f, 8.0f);
            B2BodyId extraB = b2CreateBody(worldId, extraDef);

            B2ShapeId extraShape = b2CreateCircleShape(extraB, shapeDef, circle);
            b2Shape_SetCapsule(extraShape, capsule);
            B2Polygon extraBox = b2MakeBox(0.4f, 0.3f);
            b2Shape_SetPolygon(extraShape, ref extraBox);
            B2ShapeId extraSegment = b2CreateSegmentShape(extraA, segmentDef, new B2Segment(new Vector2(-1.0f, -2.0f), new Vector2(1.0f, -2.0f)));
            b2Shape_SetSegment(extraSegment, new B2Segment(new Vector2(-2.0f, -2.0f), new Vector2(2.0f, -2.0f)));
            b2Shape_SetChainSegment(b2CreateSegmentShape(extraA, segmentDef, segment), chainSeg);

            B2MoverJointDef moverDef = b2DefaultMoverJointDef();
            moverDef.@base.bodyIdA = extraA;
            moverDef.@base.bodyIdB = extraB;
            B2JointId moverId = b2CreateMoverJoint(worldId, moverDef);
            Assert.That(b2Joint_IsValid(moverId));
            b2MoverJoint_SetLinearVelocity(moverId, new Vector2(0.5f, 0.1f));
            b2MoverJoint_SetMaxVelocityForce(moverId, new Vector2(5.0f, 6.0f));

            B2PogoJointDef pogoDef = b2DefaultPogoJointDef();
            pogoDef.@base.bodyIdA = extraA;
            pogoDef.@base.bodyIdB = extraB;
            B2JointId pogoId = b2CreatePogoJoint(worldId, pogoDef);
            Assert.That(b2Joint_IsValid(pogoId));
            b2PogoJoint_SetRestLength(pogoId, 1.5f);
            b2PogoJoint_SetSpringHertz(pogoId, 3.0f);
            b2PogoJoint_SetSpringDampingRatio(pogoId, 0.6f);

            B2BodyId tmpBodyId = b2CreateBody(worldId, extraDef);
            b2DestroyBody(tmpBodyId);
        }

        // Exercise world config mutators
        b2World_SetGravity(worldId, new Vector2(0.0f, -9.8f));
        b2World_EnableSleeping(worldId, true);
        b2World_EnableContinuous(worldId, true);
        b2World_EnableWarmStarting(worldId, true);
        b2World_SetRestitutionThreshold(worldId, 1.5f);
        b2World_SetRestitutionIterations(worldId, 2);
        b2World_EnableRestitutionPropagation(worldId, true);
        b2World_SetHitEventThreshold(worldId, 2.0f);
        b2World_SetContactTuning(worldId, 30.0f, 10.0f, 3.0f);
        b2World_SetContactRecycleDistance(worldId, 0.05f);
        b2World_SetMaxLinearSpeed(worldId, 100.0f);
        b2World_RebuildStaticTree(worldId);
        B2ExplosionDef explosion = b2DefaultExplosionDef();
        explosion.position = new B2Pos(0.0f, 4.0f);
        explosion.radius = 3.0f;
        explosion.falloff = 1.0f;
        explosion.impulsePerLength = 5.0f;
        b2World_Explode(worldId, explosion);

        // Issue all 9 query types before the first step (pre-step path)
        IssueAllQueries(worldId, groundShapeId);

        float timeStep = 1.0f / 60.0f;
        int subStepCount = 4;
        for (int i = 0; i < 60; ++i)
        {
            // Inject mutators mid-simulation to exercise interleaving with steps
            if (i == 30)
            {
                b2Body_ApplyLinearImpulseToCenter(capsuleBodyId, new Vector2(2.0f, 0.0f), true);
                b2Body_ClearForces(bodyId);
                b2Body_SetGravityScale(bodyId, 1.0f);
                b2Body_SetSafetyFactor(fastId, 0.4f);
                b2Shape_ApplyWind(capsuleShapeId, new Vector2(1.0f, 0.0f), 0.1f, 0.0f, true);
                b2Shape_ApplyBuoyancy(capsuleShapeId, new Vector2(0.0f, 1.0f), new B2Pos(0.0f, 100.0f), 2.0f, new Vector2(0.5f, 0.0f), 1.0f, 0.5f, true);
            }

            // Also issue queries mid-loop to exercise recording across steps
            if (i == 15)
            {
                IssueAllQueries(worldId, groundShapeId);
            }

            b2World_Step(worldId, timeStep, subStepCount);
        }

        b2World_StopRecording(worldId);
        b2DestroyWorld(worldId);

        // The recording buffer now holds the full session
        byte[] recData = b2Recording_GetData(rec);
        int recSize = b2Recording_GetSize(rec);
        Assert.That(recSize > 0);

        // Not upstream. Every recorded operation must occur so the replay below covers all of them.
        CheckOperationCoverage(recData, recSize);

        // Not upstream. Every argument must survive the trip through the recording and the replay.
        CheckReplayArguments(recData, recSize);

        // Replay from the buffer with the recorded worker count
        Assert.That(b2ValidateRecording(recData, recSize, 0));

        // Replay with a different worker count to prove cross-thread determinism
        Assert.That(b2ValidateRecording(recData, recSize, 4));

        // The reserved header bytes (offsets 8 and 16, formerly buildHash and simdWidth) must stay
        // ignored on read. Guards a future change that starts validating them or shrinks the header.
        {
            byte[] patched = new byte[recSize];
            Array.Copy(recData, patched, recSize);
            patched[8] = 0xAB;
            patched[9] = 0xCD;
            patched[10] = 0xEF;
            patched[11] = 0x12;
            patched[16] = 0x34;
            Assert.That(b2ValidateRecording(patched, recSize, 0));
        }

        // File round-trip: save the buffer, load it back, and replay the loaded copy
        Assert.That(b2Recording_SaveToFile(rec, s_recPath));
        B2Recording loaded = b2CreateRecordingFromFile(s_recPath);
        Assert.That(loaded != null);
        Assert.That(b2Recording_GetSize(loaded) == recSize);
        Assert.That(b2ValidateRecording(b2Recording_GetData(loaded), b2Recording_GetSize(loaded), 0));
        Assert.That(b2ValidateRecording(b2Recording_GetData(loaded), b2Recording_GetSize(loaded), 4));
        b2DestroyRecording(loaded);

        // Drive the incremental player directly. It underpins the viewer and exercises
        // per-frame stepping, restart, and the getters beyond what b2ValidateRecording covers.
        {
            B2Replay player = b2CreateReplay(recData, recSize, 0);
            Assert.That(player != null);

            // Recorded bounds frame the whole session, so they must enclose the static ground circle
            // and segment that bracket the scene from x in [-20, 20] down to the bottom of the circle
            B2AABB recBounds = b2Replay_GetInfo(player).bounds;
            Vector2 recExtents = b2AABB_Extents(recBounds);
            Assert.That(recExtents.X > 0.0f && recExtents.Y > 0.0f);
            Assert.That(recBounds.lowerBound.X <= -20.0f && recBounds.upperBound.X >= 20.0f);
            Assert.That(recBounds.lowerBound.Y <= -20.0f);

            // Build a no-op B2DebugDraw to exercise the draw path headlessly
            B2DebugDraw dd = b2DefaultDebugDraw();
            dd.DrawLineFcn = s_DrawLine;
            dd.DrawPointFcn = s_DrawPoint;
            dd.DrawPolygonFcn = s_DrawPoly;
            dd.DrawSolidCapsuleFcn = s_DrawCapsule;

            int frames = 0;
            s_drawCount = 0;
            while (b2Replay_StepFrame(player))
            {
                // Exercise the draw path on every other frame
                if (frames % 2 == 0)
                {
                    b2Replay_DrawFrameQueries(player, dd, -1);
                }
                frames += 1;
            }
            Assert.That(frames == 60);
            Assert.That(s_drawCount > 0);
            Assert.That(b2Replay_GetFrame(player) == 60);
            Assert.That(b2Replay_IsAtEnd(player));
            Assert.That(b2Replay_HasDiverged(player) == false);

            // The trailing DestroyWorld is an end marker; the world stays valid so a viewer can keep
            // drawing the final step rather than blanking at the end
            Assert.That(b2World_IsValid(b2Replay_GetWorldId(player)));

            // Restart reproduces the same run without reloading the file
            b2Replay_Restart(player);
            Assert.That(b2Replay_GetFrame(player) == 0);
            Assert.That(b2Replay_IsAtEnd(player) == false);

            int frames2 = 0;
            while (b2Replay_StepFrame(player))
            {
                frames2 += 1;
            }
            Assert.That(frames2 == 60);
            Assert.That(b2Replay_HasDiverged(player) == false);

            b2DestroyReplay(player);
        }

        // The state hash only proves the op stream stayed aligned. Read the safety factor back out of
        // the replay world so a value that is written but never restored is caught too.
        {
            B2Replay player = b2CreateReplay(recData, recSize, 0);
            Assert.That(player != null);

            // Frame 0 replays the pre-step creates, so the def value is in place
            Assert.That(b2Replay_StepFrame(player));
            Assert.That(ReplaySafetyFactor(player, "fastBody") == 0.1f);
            Assert.That(ReplaySafetyFactor(player, "dropBody") == 0.25f);

            // The setter is injected at frame 30
            while (b2Replay_StepFrame(player))
            {
            }
            Assert.That(ReplaySafetyFactor(player, "fastBody") == 0.4f);

            b2DestroyReplay(player);
        }

        b2DestroyRecording(rec);
        File.Delete(s_recPath);
    }

    // Recording started mid-stream snapshots the live world as its seed. Those seed bodies are restored
    // as a struct image on replay and never pass through the CreateBody hook, so the player must seed
    // its outliner body list from the restored world. Guards that path, which drives the viewer Outline.
    [Test]
    public void RecordingOutlinerTest()
    {
        B2WorldDef worldDef = b2DefaultWorldDef();
        worldDef.gravity = new Vector2(0.0f, -10.0f);
        worldDef.workerCount = 1;
        B2WorldId worldId = b2CreateWorld(worldDef);

        // Build a scene before recording so the bodies live in the seed snapshot, not the op stream
        B2BodyDef groundDef = b2DefaultBodyDef();
        B2BodyId groundId = b2CreateBody(worldId, groundDef);
        B2ShapeDef groundShapeDef = b2DefaultShapeDef();
        B2Circle groundCircle = new B2Circle(new Vector2(0.0f, 0.0f), 10.0f);
        b2CreateCircleShape(groundId, groundShapeDef, groundCircle);

        int dynamicCount = 3;
        for (int i = 0; i < dynamicCount; ++i)
        {
            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.type = B2BodyType.b2_dynamicBody;
            bodyDef.position = new B2Pos((float)i, 4.0f);
            B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
            B2ShapeDef shapeDef = b2DefaultShapeDef();
            B2Circle circle = new B2Circle(new Vector2(0.0f, 0.0f), 0.5f);
            b2CreateCircleShape(bodyId, shapeDef, circle);
        }
        int expectedBodies = 1 + dynamicCount;

        // Settle a step, then start recording with the scene already present (non-empty seed)
        b2World_Step(worldId, 1.0f / 60.0f, 4);

        B2Recording rec = b2CreateRecording(0);
        b2World_StartRecording(worldId, rec);
        for (int i = 0; i < 10; ++i)
        {
            b2World_Step(worldId, 1.0f / 60.0f, 4);
        }
        b2World_StopRecording(worldId);
        b2DestroyWorld(worldId);

        byte[] recData = b2Recording_GetData(rec);
        int recSize = b2Recording_GetSize(rec);
        Assert.That(recSize > 0);

        B2Replay player = b2CreateReplay(recData, recSize, 0);
        Assert.That(player != null);

        // The outliner list must be populated from the seed snapshot before any frame is stepped, and
        // match the live body count of the restored world (no destroys yet, so no nulled holes)
        B2WorldId replayWorldId = b2Replay_GetWorldId(player);
        int seedCount = b2Replay_GetBodyCount(player);
        Assert.That(seedCount == expectedBodies);
        Assert.That(seedCount == b2World_GetCounters(replayWorldId).bodyCount);

        // Each seeded id is a valid handle into the replay world
        for (int ord = 0; ord < seedCount; ++ord)
        {
            Assert.That(b2Body_IsValid(b2Replay_GetBodyId(player, ord)));
        }

        while (b2Replay_StepFrame(player))
        {
        }

        // Restart rolls the outliner list back to its frame-0 seed contents
        b2Replay_Restart(player);
        Assert.That(b2Replay_GetBodyCount(player) == seedCount);

        b2DestroyReplay(player);
        b2DestroyRecording(rec);
    }

    // Deep hash of a replay world, the ground truth a keyframe seek must reproduce
    private static ulong ReplayDeepHash(B2Replay player)
    {
        return b2HashWorldStateDeep(b2GetWorldFromId(b2Replay_GetWorldId(player)));
    }

    // A backward seek restores the nearest keyframe and re-steps the gap, so it must land on the exact
    // state a linear forward replay would. Compares scattered backward and forward seeks against a
    // forward-only deep-hash table at the given worker count. A positive budgetBytes tightens the
    // keyframe policy on the player under test to force repeated budget eviction; the forward-only
    // reference is left at the default policy since it never seeks back.
    private static void CheckKeyframeSeek(byte[] recData, int recSize, int workerCount, int budgetBytes, int minInterval)
    {
        // Forward-only reference: a fresh player never seeks backward, so it never restores a keyframe
        // and gives the linear ground truth deep hash at every frame
        B2Replay reference = b2CreateReplay(recData, recSize, workerCount);
        Assert.That(reference != null);
        int frameCount = b2Replay_GetInfo(reference).frameCount;
        Assert.That(frameCount > 0);

        ulong[] refHash = new ulong[frameCount + 1];
        refHash[0] = ReplayDeepHash(reference);
        for (int f = 1; f <= frameCount; ++f)
        {
            Assert.That(b2Replay_StepFrame(reference));
            refHash[f] = ReplayDeepHash(reference);
        }
        Assert.That(b2Replay_HasDiverged(reference) == false);
        b2DestroyReplay(reference);

        // Player under test: play to the end so the keyframe ring is fully populated (and an eviction
        // has fired under a tight budget), then seek around it
        B2Replay player = b2CreateReplay(recData, recSize, workerCount);
        Assert.That(player != null);
        if (budgetBytes > 0)
        {
            b2Replay_SetKeyframePolicy(player, budgetBytes, minInterval);
        }
        while (b2Replay_StepFrame(player))
        {
        }
        Assert.That(b2Replay_GetFrame(player) == frameCount);

        // Targets jump backward and forward: below the first keyframe (1, 5), onto exact interval
        // multiples (128, 256), and around the eviction boundary near frame 272
        int[] targets = { frameCount, 1, frameCount - 1, 290, 17, 271, 256, 128, 33, 200, 5, 300, 100, frameCount };
        for (int i = 0; i < targets.Length; ++i)
        {
            int t = targets[i];
            if (t > frameCount)
            {
                t = frameCount;
            }
            b2Replay_SeekFrame(player, t);
            Assert.That(b2Replay_GetFrame(player) == t);
            Assert.That(b2Replay_HasDiverged(player) == false);
            ulong got = ReplayDeepHash(player);
            if (got != refHash[t])
            {
                Assert.Fail($"keyframe seek mismatch at frame {t} (wc {workerCount}): got {got} want {refHash[t]}");
            }
        }

        b2DestroyReplay(player);
    }

    // Fast backward seeking via keyframes must be bit-identical to a linear replay. Records enough frames
    // to fill the keyframe ring and trigger one eviction, then verifies seeks at two worker counts.
    [Test]
    public void RecordingKeyframeTest()
    {
        B2WorldDef worldDef = b2DefaultWorldDef();
        worldDef.gravity = new Vector2(0.0f, -10.0f);
        worldDef.workerCount = 1;
        B2WorldId worldId = b2CreateWorld(worldDef);

        // Ground
        B2BodyDef groundDef = b2DefaultBodyDef();
        B2BodyId groundId = b2CreateBody(worldId, groundDef);
        B2ShapeDef groundShapeDef = b2DefaultShapeDef();
        B2Polygon groundBox = b2MakeBox(20.0f, 1.0f);
        b2CreatePolygonShape(groundId, groundShapeDef, groundBox);

        // A light stack of dynamic boxes so the world keeps evolving each step (settling, then sleeping)
        // without the cost of joints. The offset start makes the stack topple a little, lengthening the
        // dynamic phase that discriminates a faithful restore.
        for (int i = 0; i < 8; ++i)
        {
            B2BodyDef bd = b2DefaultBodyDef();
            bd.type = B2BodyType.b2_dynamicBody;
            bd.position = new B2Pos(0.05f * (float)i, 2.0f + 1.1f * (float)i);
            B2BodyId id = b2CreateBody(worldId, bd);
            B2ShapeDef sd = b2DefaultShapeDef();
            sd.density = 1.0f;
            B2Polygon box = b2MakeBox(0.5f, 0.5f);
            b2CreatePolygonShape(id, sd, box);
        }

        B2Recording rec = b2CreateRecording(0);
        b2World_StartRecording(worldId, rec);

        // 320 steps fills the 16-deep ring (keyframes at 16..256) and fires the eviction at 272
        for (int i = 0; i < 320; ++i)
        {
            b2World_Step(worldId, 1.0f / 60.0f, 4);
        }

        b2World_StopRecording(worldId);
        b2DestroyWorld(worldId);

        byte[] recData = b2Recording_GetData(rec);
        int recSize = b2Recording_GetSize(rec);
        Assert.That(recSize > 0);

        // Measure one snapshot so the tight budget holds only a handful of keyframes, forcing the
        // interval-doubling eviction during the 320-frame replay
        B2Replay probe = b2CreateReplay(recData, recSize, 0);
        Assert.That(probe != null);
        int snapSize = b2World_GetSnapshot(b2Replay_GetWorldId(probe), null, 0);
        b2DestroyReplay(probe);
        Assert.That(snapSize > 0);
        int tightBudget = 6 * snapSize;

        // Default policy (capture + restore, no eviction) and a tight budget (forces eviction and the
        // SetKeyframePolicy path), each at the recorded worker count and a different one
        CheckKeyframeSeek(recData, recSize, 0, 0, 0);
        CheckKeyframeSeek(recData, recSize, 4, 0, 0);
        CheckKeyframeSeek(recData, recSize, 0, tightBudget, 8);
        CheckKeyframeSeek(recData, recSize, 4, tightBudget, 8);

        b2DestroyRecording(rec);
    }

    // Build a settling pyramid: heavy stacking contact churn and warm starting, the regime where the
    // replay-scrub divergence appears. A small drop gap keeps the early steps actively colliding.
    private static void BuildScrubPyramid(B2WorldId worldId, int baseCount)
    {
        B2BodyDef bd = b2DefaultBodyDef();
        bd.position = new B2Pos(0.0f, -1.0f);
        B2BodyId groundId = b2CreateBody(worldId, bd);
        B2Polygon groundBox = b2MakeBox(40.0f, 1.0f);
        B2ShapeDef gsd = b2DefaultShapeDef();
        b2CreatePolygonShape(groundId, gsd, groundBox);

        float h = 0.5f;
        float pitch = 2.0f * h + 0.05f;
        B2Polygon box = b2MakeBox(h, h);
        B2ShapeDef sd = b2DefaultShapeDef();
        sd.density = 1.0f;

        for (int row = 0; row < baseCount; ++row)
        {
            int count = baseCount - row;
            float y = h + (float)row * pitch;
            float xStart = -0.5f * (float)(count - 1) * pitch;
            for (int col = 0; col < count; ++col)
            {
                B2BodyDef body = b2DefaultBodyDef();
                body.type = B2BodyType.b2_dynamicBody;
                body.position = new B2Pos(xStart + (float)col * pitch, y);
                B2BodyId id = b2CreateBody(worldId, body);
                b2CreatePolygonShape(id, sd, box);
            }
        }
    }

    private static void BuildPyramidScene(B2WorldId worldId)
    {
        BuildScrubPyramid(worldId, 6);
    }

    // Keep traversing so an all-hits ray reports every shape in pure tree-traversal order
    private static float s_keepAllCastFcn(B2ShapeId id, B2Pos point, Vector2 normal, float fraction, ref object ctx)
    {
        return 1.0f;
    }

    // Issue many-hit spatial queries over the active region. Hit ORDER is the broad-phase tree traversal
    // order, which a keyframe restore must reproduce or query re-verification flags a divergence.
    private static void IssuePileQueries(B2WorldId worldId)
    {
        B2QueryFilter filter = b2DefaultQueryFilter();

        B2AABB aabb = new B2AABB(new Vector2(-12.0f, -2.0f), new Vector2(12.0f, 22.0f));
        b2World_OverlapAABB(worldId, b2Pos_zero, aabb, filter, s_overlapFcn, null);

        b2World_CastRay<object>(worldId, new B2Pos(-12.0f, 10.0f), new Vector2(24.0f, 0.0f), filter, s_keepAllCastFcn, null);
        b2World_CastRay<object>(worldId, new B2Pos(0.0f, 22.0f), new Vector2(0.0f, -24.0f), filter, s_keepAllCastFcn, null);
    }

    // Record stepCount frames of a freshly built scene at the given worker count. When withQueries is set,
    // many-hit queries are issued each step (recorded and re-verified on replay), exposing broad-phase
    // traversal-order drift after a keyframe restore.
    private static B2Recording RecordSceneEx(Action<B2WorldId> build, int workerCount, int stepCount, bool withQueries)
    {
        B2WorldDef wd = b2DefaultWorldDef();
        wd.workerCount = workerCount;
        B2WorldId worldId = b2CreateWorld(wd);
        build(worldId);

        B2Recording rec = b2CreateRecording(0);
        b2World_StartRecording(worldId, rec);
        for (int i = 0; i < stepCount; ++i)
        {
            b2World_Step(worldId, 1.0f / 60.0f, 4);
            if (withQueries)
            {
                IssuePileQueries(worldId);
            }
        }
        b2World_StopRecording(worldId);
        b2DestroyWorld(worldId);
        return rec;
    }

    private static B2Recording RecordScene(Action<B2WorldId> build, int workerCount, int stepCount)
    {
        return RecordSceneEx(build, workerCount, stepCount, false);
    }

    // Drives the actual timeline-scrub path: seek to every frame, walking the scrubber from end to start,
    // via the keyframe machinery and compare the replay deep hash against a linear forward reference. A
    // tight budget forces keyframe eviction so seeks restore from distant keyframes and re-step long gaps,
    // the stress a calm sparse seek list never reaches. Returns 0 on success, 1 on the first bad frame.
    private static void CheckScrubAllFrames(byte[] recData, int recSize, int workerCount, int budgetBytes, int minInterval)
    {
        B2Replay reference = b2CreateReplay(recData, recSize, workerCount);
        Assert.That(reference != null);
        int frameCount = b2Replay_GetInfo(reference).frameCount;
        Assert.That(frameCount > 0);

        ulong[] refHash = new ulong[frameCount + 1];
        refHash[0] = ReplayDeepHash(reference);
        for (int f = 1; f <= frameCount; ++f)
        {
            Assert.That(b2Replay_StepFrame(reference));
            refHash[f] = ReplayDeepHash(reference);
        }
        Assert.That(b2Replay_HasDiverged(reference) == false);
        b2DestroyReplay(reference);

        B2Replay player = b2CreateReplay(recData, recSize, workerCount);
        Assert.That(player != null);
        if (budgetBytes > 0)
        {
            b2Replay_SetKeyframePolicy(player, budgetBytes, minInterval);
        }
        while (b2Replay_StepFrame(player))
        {
        }

        for (int t = frameCount; t >= 0; --t)
        {
            b2Replay_SeekFrame(player, t);
            Assert.That(b2Replay_GetFrame(player) == t);
            ulong got = ReplayDeepHash(player);
            bool diverged = b2Replay_HasDiverged(player);
            if (got != refHash[t] || diverged)
            {
                // Deep hash matches but the player diverged => an order sensitive query re-verification
                // failed (broad-phase traversal order), not the simulation state
                string kind = (got == refHash[t]) ? "query-order" : "state";
                Assert.Fail($"scrub mismatch at frame {t} (wc {workerCount} budget {budgetBytes}): {kind} divergence (deep got {got} want {refHash[t]})");
            }
        }

        b2DestroyReplay(player);
    }

    // Scrub every frame of a recording at both a tight (eviction, long re-steps) and the default
    // keyframe budget. Returns 0 on success.
    private static void ScrubRecording(B2Recording rec, int workerCount)
    {
        byte[] recData = b2Recording_GetData(rec);
        int recSize = b2Recording_GetSize(rec);
        Assert.That(recSize > 0);

        B2Replay probe = b2CreateReplay(recData, recSize, 0);
        Assert.That(probe != null);
        int snapSize = b2World_GetSnapshot(b2Replay_GetWorldId(probe), null, 0);
        b2DestroyReplay(probe);
        int tightBudget = 4 * snapSize;

        CheckScrubAllFrames(recData, recSize, workerCount, tightBudget, 8);
        CheckScrubAllFrames(recData, recSize, workerCount, 0, 0);
    }

    // Feature coverage for the timeline-scrub path: a backward seek restores a keyframe and re-steps the
    // gap, landing on the exact linear-replay state at every frame, under the default and a tight
    // (eviction) keyframe budget. A small scene at one worker keeps it fast and deterministic. Cross
    // worker determinism is RestepRaceTest's job.
    [Test]
    public void RecordingScrubTest()
    {
        B2Recording rec = RecordScene(BuildPyramidScene, 1, 80);
        ScrubRecording(rec, 1);
        b2DestroyRecording(rec);
    }

    // Feature coverage for query re-verification on scrub: queries issued each step are recorded and
    // replayed in order (broad-phase traversal order, which the deep state hash does not cover). Same
    // small scene at one worker.
    [Test]
    public void RecordingQueryScrubTest()
    {
        B2Recording rec = RecordSceneEx(BuildPyramidScene, 1, 80, true);
        ScrubRecording(rec, 1);
        b2DestroyRecording(rec);
    }

    // Re-step the same fixed mid-churn state many times at a high worker count. A deterministic engine
    // returns the same deep hash every time; any variation is a multithreaded race. Scrubbing re-steps
    // the same frames repeatedly, so a rare race surfaces there even though a single linear pass hides
    // it. Returns 0 if every repetition agrees, 1 on the first divergent repetition.
    private static void RestepRaceStress(Action<B2WorldId> build, string name, int workerCount, int churnFrame, int restepCount, int reps)
    {
        float dt = 1.0f / 60.0f;
        int subSteps = 4;

        B2WorldDef wd = b2DefaultWorldDef();
        wd.workerCount = workerCount;
        B2WorldId liveId = b2CreateWorld(wd);
        build(liveId);
        for (int i = 0; i < churnFrame; ++i)
        {
            b2World_Step(liveId, dt, subSteps);
        }

        int size = b2World_GetSnapshot(liveId, null, 0);
        byte[] image = new byte[size];
        b2World_GetSnapshot(liveId, image, size);
        b2DestroyWorld(liveId);

        B2WorldDef cd = b2DefaultWorldDef();
        cd.workerCount = workerCount;
        B2WorldId cloneId = b2CreateWorld(cd);
        B2World clone = b2GetWorldFromId(cloneId);

        ulong reference = 0;
        for (int rep = 0; rep < reps; ++rep)
        {
            Assert.That(b2World_RestoreFromSnapshot(cloneId, image, size));
            for (int s = 0; s < restepCount; ++s)
            {
                b2World_Step(cloneId, dt, subSteps);
            }
            ulong h = b2HashWorldStateDeep(clone);
            if (rep == 0)
            {
                reference = h;
            }
            else if (h != reference)
            {
                Assert.Fail($"restep race: {name} rep {rep} differs (wc {workerCount} churn {churnFrame} restep {restepCount}): {h} vs ref {reference}");
            }
        }

        b2DestroyWorld(cloneId);
    }

    // Re-stepping a fixed state must give the same result every time. The determinism risk is the
    // island-split-for-sleep candidate pick: each worker keeps its sleepiest candidate, so on a sleep
    // time tie between two split-needing islands the per-worker winner depends on which worker stole the
    // body. Two workers put many islands on each worker, so a single worker reliably sees two tied
    // candidates and the pick diverges on the first comparison. Eight workers spread the bodies thin and
    // hide it for hundreds of reps. Junkyard at this frame has many debris islands sleeping together,
    // the ties the bug needs.
    [Test]
    public void ReStepRaceTest()
    {
        RestepRaceStress(worldId => CreateJunkyard(worldId), "junkyard", 2, 150, 50, 16);
    }

    // Records are [u8 opcode][u24 payload size][payload], after a 32 byte header and the seed snapshot
    private static IEnumerable<(byte opcode, int offset, int size)> EnumerateRecords(byte[] data, int size)
    {
        int cursor = 32 + (int)BitConverter.ToUInt64(data, 24);
        while (cursor < size)
        {
            int payloadSize = data[cursor + 1] | (data[cursor + 2] << 8) | (data[cursor + 3] << 16);
            yield return (data[cursor], cursor + 4, payloadSize);
            cursor += 4 + payloadSize;
        }
    }

    private static void CheckOperationCoverage(byte[] data, int size)
    {
        HashSet<byte> seen = new HashSet<byte>();
        foreach ((byte opcode, int _, int _) in EnumerateRecords(data, size))
        {
            seen.Add(opcode);
        }

        Type opType = typeof(B2Recording).Assembly.GetType("Box2D.NET.B2RecOp");
        List<string> missing = new List<string>();
        foreach (object op in Enum.GetValues(opType))
        {
            if (seen.Contains((byte)op) == false)
            {
                missing.Add(op.ToString());
            }
        }

        Assert.That(missing, Is.Empty, string.Join(", ", missing));
    }

    // Record the replay world while it replays. Every API call goes through both the reader and the writer, so the
    // two operation streams must agree byte for byte, apart from the world id.
    private static void CheckReplayArguments(byte[] data, int size)
    {
        B2Replay player = b2CreateReplay(data, size, 1);
        Assert.That(player != null);
        B2WorldId replayWorldId = b2Replay_GetWorldId(player);
        B2Recording copy = b2CreateRecording(0);
        b2World_StartRecording(replayWorldId, copy);
        while (b2Replay_StepFrame(player))
        {
        }

        b2World_StopRecording(replayWorldId);
        b2DestroyReplay(player);

        byte[] copyData = b2Recording_GetData(copy);
        List<(byte opcode, int offset, int size)> expected = new List<(byte, int, int)>(EnumerateRecords(data, size));
        List<(byte opcode, int offset, int size)> actual = new List<(byte, int, int)>(EnumerateRecords(copyData, b2Recording_GetSize(copy)));
        Assert.That(actual.Count, Is.EqualTo(expected.Count));

        Type opType = typeof(B2Recording).Assembly.GetType("Box2D.NET.B2RecOp");
        List<string> differences = new List<string>();

        // Both streams end with a Step and a StateHash that start with the world id
        ReadOnlySpan<byte> worldBytes = data.AsSpan(expected[^1].offset, 4);
        ReadOnlySpan<byte> replayWorldBytes = copyData.AsSpan(actual[^1].offset, 4);
        for (int i = 0; i < expected.Count; ++i)
        {
            ReadOnlySpan<byte> a = data.AsSpan(expected[i].offset, expected[i].size);
            ReadOnlySpan<byte> b = copyData.AsSpan(actual[i].offset, actual[i].size);
            bool isWorldCall = a.Length >= 4 && b.Length >= 4 && a.Slice(0, 4).SequenceEqual(worldBytes) && b.Slice(0, 4).SequenceEqual(replayWorldBytes);
            if (isWorldCall)
            {
                a = a.Slice(4);
                b = b.Slice(4);
            }

            if (expected[i].opcode != actual[i].opcode || a.SequenceEqual(b) == false)
            {
                differences.Add($"{i}: {Enum.ToObject(opType, expected[i].opcode)} {Convert.ToHexString(a)} vs {Enum.ToObject(opType, actual[i].opcode)} {Convert.ToHexString(b)}");
            }
        }

        b2DestroyRecording(copy);
        Assert.That(differences, Is.Empty, string.Join("\n", differences));
    }

    // Not upstream. A replay that does not match the recording must be reported, and a recording that
    // was cut short must not throw.
    [Test]
    public void DamagedRecordingTest()
    {
        B2Recording rec = RecordSceneEx(BuildPyramidScene, 1, 40, true);
        int size = b2Recording_GetSize(rec);
        byte[] data = b2Recording_GetData(rec).AsSpan(0, size).ToArray();
        b2DestroyRecording(rec);
        Assert.That(b2ValidateRecording(data, size, 1));

        // Change the time step of one step: [world id][time step][sub-step count]
        List<(byte opcode, int offset, int size)> steps = new List<(byte, int, int)>();
        foreach ((byte opcode, int offset, int size) record in EnumerateRecords(data, size))
        {
            if (record.opcode == 0x80)
            {
                steps.Add(record);
            }
        }

        Assert.That(steps.Count, Is.EqualTo(40));
        byte[] damaged = (byte[])data.Clone();
        int timeStepOffset = steps[20].offset + steps[20].size - 8;
        Assert.That(BitConverter.ToSingle(damaged, timeStepOffset), Is.EqualTo(1.0f / 60.0f));
        BitConverter.GetBytes(1.0f / 30.0f).CopyTo(damaged, timeStepOffset);
        Assert.That(b2ValidateRecording(damaged, size, 1), Is.False);

        B2Replay player = b2CreateReplay(damaged, size, 1);
        while (b2Replay_StepFrame(player))
        {
        }

        Assert.That(b2Replay_HasDiverged(player));
        Assert.That(b2Replay_GetDivergeFrame(player), Is.EqualTo(21));
        b2DestroyReplay(player);

        for (int length = 0; length < size; length += 1 + size / 97)
        {
            Assert.DoesNotThrow(() => b2ValidateRecording(data, length, 1), $"{length} of {size} bytes");
        }
    }
}
