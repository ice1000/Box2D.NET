// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Buffers.Binary;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2Ids;
using static Box2D.NET.B2Joints;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Types;

namespace Box2D.NET
{
    /// <summary>
    /// Bounds checked reads that mirror the writers in B2Recordings. A failed read clears the ok flag and
    /// yields default values, so a truncated file fails rather than producing garbage.
    /// </summary>
    internal static class B2RecReaders
    {
        // Consume size bytes. Returns an empty span and fails the reader on overrun.
        private static ReadOnlySpan<byte> b2RecTake(ref B2RecReader rdr, int size)
        {
            if (rdr.ok == false || size < 0 || size > rdr.size - rdr.cursor)
            {
                rdr.ok = false;
                return default;
            }

            ReadOnlySpan<byte> span = rdr.data.AsSpan(rdr.cursor, size);
            rdr.cursor += size;
            return span;
        }

        // Check an element count taken from an untrusted file before it reaches an allocation
        internal static bool b2RecCheckCount(ref B2RecReader rdr, int count, int minElementSize)
        {
            if (rdr.ok == false || count < 0 || count > (rdr.size - rdr.cursor) / minElementSize)
            {
                rdr.ok = false;
            }

            return rdr.ok;
        }

        internal static byte b2RecR_U8(ref B2RecReader rdr)
        {
            ReadOnlySpan<byte> b = b2RecTake(ref rdr, 1);
            return rdr.ok ? b[0] : (byte)0;
        }

        internal static ushort b2RecR_U16(ref B2RecReader rdr)
        {
            ReadOnlySpan<byte> b = b2RecTake(ref rdr, 2);
            return rdr.ok ? BinaryPrimitives.ReadUInt16LittleEndian(b) : (ushort)0;
        }

        internal static int b2RecR_U24(ref B2RecReader rdr)
        {
            ReadOnlySpan<byte> b = b2RecTake(ref rdr, 3);
            return rdr.ok ? b[0] | (b[1] << 8) | (b[2] << 16) : 0;
        }

        internal static uint b2RecR_U32(ref B2RecReader rdr)
        {
            ReadOnlySpan<byte> b = b2RecTake(ref rdr, 4);
            return rdr.ok ? BinaryPrimitives.ReadUInt32LittleEndian(b) : 0;
        }

        internal static ulong b2RecR_U64(ref B2RecReader rdr)
        {
            ReadOnlySpan<byte> b = b2RecTake(ref rdr, 8);
            return rdr.ok ? BinaryPrimitives.ReadUInt64LittleEndian(b) : 0;
        }

        internal static int b2RecR_I32(ref B2RecReader rdr)
        {
            return (int)b2RecR_U32(ref rdr);
        }

        internal static float b2RecR_F32(ref B2RecReader rdr)
        {
            return BitConverter.UInt32BitsToSingle(b2RecR_U32(ref rdr));
        }

        internal static bool b2RecR_BOOL(ref B2RecReader rdr)
        {
            return b2RecR_U8(ref rdr) != 0;
        }

        internal static Vector2 b2RecR_VEC2(ref B2RecReader rdr)
        {
            Vector2 v;
            v.X = b2RecR_F32(ref rdr);
            v.Y = b2RecR_F32(ref rdr);
            return v;
        }

        internal static B2Rot b2RecR_ROT(ref B2RecReader rdr)
        {
            float c = b2RecR_F32(ref rdr);
            float s = b2RecR_F32(ref rdr);
            return new B2Rot(c, s);
        }

        internal static B2Transform b2RecR_XF(ref B2RecReader rdr)
        {
            Vector2 p = b2RecR_VEC2(ref rdr);
            B2Rot q = b2RecR_ROT(ref rdr);
            return new B2Transform(p, q);
        }

        internal static B2Pos b2RecR_POSITION(ref B2RecReader rdr)
        {
            float x = b2RecR_F32(ref rdr);
            float y = b2RecR_F32(ref rdr);
            return new B2Pos(x, y);
        }

        internal static B2WorldTransform b2RecR_WORLDXF(ref B2RecReader rdr)
        {
            B2Pos p = b2RecR_POSITION(ref rdr);
            B2Rot q = b2RecR_ROT(ref rdr);
            return new B2WorldTransform(p, q);
        }

        internal static B2WorldId b2RecR_WORLDID(ref B2RecReader rdr)
        {
            return b2LoadWorldId(b2RecR_U32(ref rdr));
        }

        internal static B2BodyId b2RecR_BODYID(ref B2RecReader rdr)
        {
            return b2LoadBodyId(b2RecR_U64(ref rdr));
        }

        internal static B2ShapeId b2RecR_SHAPEID(ref B2RecReader rdr)
        {
            return b2LoadShapeId(b2RecR_U64(ref rdr));
        }

        internal static B2ChainId b2RecR_CHAINID(ref B2RecReader rdr)
        {
            return b2LoadChainId(b2RecR_U64(ref rdr));
        }

        internal static B2JointId b2RecR_JOINTID(ref B2RecReader rdr)
        {
            return b2LoadJointId(b2RecR_U64(ref rdr));
        }

        private static T b2RecR_Raw<T>(ref B2RecReader rdr) where T : unmanaged
        {
            ReadOnlySpan<byte> b = b2RecTake(ref rdr, Unsafe.SizeOf<T>());
            return rdr.ok ? MemoryMarshal.Read<T>(b) : default;
        }

        internal static B2Circle b2RecR_CIRCLE(ref B2RecReader rdr)
        {
            return b2RecR_Raw<B2Circle>(ref rdr);
        }

        internal static B2Capsule b2RecR_CAPSULE(ref B2RecReader rdr)
        {
            return b2RecR_Raw<B2Capsule>(ref rdr);
        }

        internal static B2Segment b2RecR_SEGMENT(ref B2RecReader rdr)
        {
            return b2RecR_Raw<B2Segment>(ref rdr);
        }

        internal static B2Polygon b2RecR_POLYGON(ref B2RecReader rdr)
        {
            return b2RecR_Raw<B2Polygon>(ref rdr);
        }

        internal static B2ChainSegment b2RecR_CHAINSEG(ref B2RecReader rdr)
        {
            return b2RecR_Raw<B2ChainSegment>(ref rdr);
        }

        internal static B2Filter b2RecR_FILTER(ref B2RecReader rdr)
        {
            ulong categoryBits = b2RecR_U64(ref rdr);
            ulong maskBits = b2RecR_U64(ref rdr);
            int groupIndex = b2RecR_I32(ref rdr);
            return new B2Filter(categoryBits, maskBits, groupIndex);
        }

        internal static B2SurfaceMaterial b2RecR_MATERIAL(ref B2RecReader rdr)
        {
            B2SurfaceMaterial m = b2DefaultSurfaceMaterial();
            m.friction = b2RecR_F32(ref rdr);
            m.restitution = b2RecR_F32(ref rdr);
            m.rollingResistance = b2RecR_F32(ref rdr);
            m.tangentSpeed = b2RecR_F32(ref rdr);
            m.userMaterialId = b2RecR_U64(ref rdr);
            m.customColor = b2RecR_U32(ref rdr);
            return m;
        }

        internal static B2MassData b2RecR_MASSDATA(ref B2RecReader rdr)
        {
            float mass = b2RecR_F32(ref rdr);
            Vector2 center = b2RecR_VEC2(ref rdr);
            float rotationalInertia = b2RecR_F32(ref rdr);
            return new B2MassData(mass, center, rotationalInertia);
        }

        internal static string b2RecR_STR(ref B2RecReader rdr)
        {
            ushort length = b2RecR_U16(ref rdr);
            if (rdr.ok == false || length == 0xFFFF)
            {
                return null;
            }

            ReadOnlySpan<byte> b = b2RecTake(ref rdr, length);
            return Encoding.UTF8.GetString(b);
        }

        // Def readers: start from the default def to get the internal value, then overlay the fields

        internal static B2ChainDef b2RecR_CHAINDEF(ref B2RecReader rdr)
        {
            B2ChainDef def = b2DefaultChainDef();
            b2RecR_U64(ref rdr); // userData (not preserved)

            int pointCount = b2RecR_I32(ref rdr);
            if (b2RecCheckCount(ref rdr, pointCount, 2 * sizeof(float)) == false)
            {
                return def;
            }

            def.points = new Vector2[pointCount];
            def.pointCount = pointCount;
            for (int i = 0; i < pointCount; ++i)
            {
                def.points[i] = b2RecR_VEC2(ref rdr);
            }

            def.ghost1 = b2RecR_VEC2(ref rdr);
            def.ghost2 = b2RecR_VEC2(ref rdr);

            int materialCount = b2RecR_I32(ref rdr);
            if (b2RecCheckCount(ref rdr, materialCount, 4 * sizeof(float) + sizeof(ulong) + sizeof(uint)) == false)
            {
                return def;
            }

            def.materials = new B2SurfaceMaterial[materialCount];
            def.materialCount = materialCount;
            for (int i = 0; i < materialCount; ++i)
            {
                def.materials[i] = b2RecR_MATERIAL(ref rdr);
            }

            def.filter = b2RecR_FILTER(ref rdr);
            def.isLoop = b2RecR_BOOL(ref rdr);
            def.enableSensorEvents = b2RecR_BOOL(ref rdr);
            return def;
        }

        internal static B2BodyDef b2RecR_BODYDEF(ref B2RecReader rdr)
        {
            B2BodyDef def = b2DefaultBodyDef();
            def.type = (B2BodyType)b2RecR_I32(ref rdr);
            def.position = b2RecR_POSITION(ref rdr);
            def.rotation = b2RecR_ROT(ref rdr);
            def.linearVelocity = b2RecR_VEC2(ref rdr);
            def.angularVelocity = b2RecR_F32(ref rdr);
            def.linearDamping = b2RecR_F32(ref rdr);
            def.angularDamping = b2RecR_F32(ref rdr);
            def.gravityScale = b2RecR_F32(ref rdr);
            def.sleepThreshold = b2RecR_F32(ref rdr);
            def.safetyFactor = b2RecR_F32(ref rdr);

            def.name = b2RecR_STR(ref rdr);

            b2RecR_U64(ref rdr); // userData (not preserved)
            def.fixedRotation = b2RecR_BOOL(ref rdr);
            def.enableSleep = b2RecR_BOOL(ref rdr);
            def.isAwake = b2RecR_BOOL(ref rdr);
            def.isBullet = b2RecR_BOOL(ref rdr);
            def.isEnabled = b2RecR_BOOL(ref rdr);
            def.allowFastRotation = b2RecR_BOOL(ref rdr);
            def.enableContactRecycling = b2RecR_BOOL(ref rdr);
            return def;
        }

        internal static B2ShapeDef b2RecR_SHAPEDEF(ref B2RecReader rdr)
        {
            B2ShapeDef def = b2DefaultShapeDef();
            b2RecR_U64(ref rdr); // userData (not preserved)
            def.material = b2RecR_MATERIAL(ref rdr);
            def.density = b2RecR_F32(ref rdr);
            def.filter = b2RecR_FILTER(ref rdr);
            def.enableCustomFiltering = b2RecR_BOOL(ref rdr);
            def.isSensor = b2RecR_BOOL(ref rdr);
            def.enableSensorEvents = b2RecR_BOOL(ref rdr);
            def.enableContactEvents = b2RecR_BOOL(ref rdr);
            def.enableHitEvents = b2RecR_BOOL(ref rdr);
            def.enablePreSolveEvents = b2RecR_BOOL(ref rdr);
            def.invokeContactCreation = b2RecR_BOOL(ref rdr);
            def.updateBodyMass = b2RecR_BOOL(ref rdr);
            return def;
        }

        internal static B2ExplosionDef b2RecR_EXPLOSIONDEF(ref B2RecReader rdr)
        {
            B2ExplosionDef def = b2DefaultExplosionDef();
            def.maskBits = b2RecR_U64(ref rdr);
            def.position = b2RecR_POSITION(ref rdr);
            def.radius = b2RecR_F32(ref rdr);
            def.falloff = b2RecR_F32(ref rdr);
            def.impulsePerLength = b2RecR_F32(ref rdr);
            return def;
        }

        private static void b2RecR_JointBase(ref B2RecReader rdr, ref B2JointDef @base)
        {
            b2RecR_U64(ref rdr); // userData
            @base.bodyIdA = b2RecR_BODYID(ref rdr);
            @base.bodyIdB = b2RecR_BODYID(ref rdr);
            @base.localFrameA = b2RecR_XF(ref rdr);
            @base.localFrameB = b2RecR_XF(ref rdr);
            @base.forceThreshold = b2RecR_F32(ref rdr);
            @base.torqueThreshold = b2RecR_F32(ref rdr);
            @base.constraintHertz = b2RecR_F32(ref rdr);
            @base.constraintDampingRatio = b2RecR_F32(ref rdr);
            @base.drawScale = b2RecR_F32(ref rdr);
            @base.collideConnected = b2RecR_BOOL(ref rdr);
        }

        internal static B2DistanceJointDef b2RecR_DISTANCEJOINTDEF(ref B2RecReader rdr)
        {
            B2DistanceJointDef def = b2DefaultDistanceJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.length = b2RecR_F32(ref rdr);
            def.enableSpring = b2RecR_BOOL(ref rdr);
            def.lowerSpringForce = b2RecR_F32(ref rdr);
            def.upperSpringForce = b2RecR_F32(ref rdr);
            def.hertz = b2RecR_F32(ref rdr);
            def.dampingRatio = b2RecR_F32(ref rdr);
            def.enableLimit = b2RecR_BOOL(ref rdr);
            def.minLength = b2RecR_F32(ref rdr);
            def.maxLength = b2RecR_F32(ref rdr);
            def.enableMotor = b2RecR_BOOL(ref rdr);
            def.maxMotorForce = b2RecR_F32(ref rdr);
            def.motorSpeed = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2FilterJointDef b2RecR_FILTERJOINTDEF(ref B2RecReader rdr)
        {
            B2FilterJointDef def = b2DefaultFilterJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            return def;
        }

        internal static B2MotorJointDef b2RecR_MOTORJOINTDEF(ref B2RecReader rdr)
        {
            B2MotorJointDef def = b2DefaultMotorJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.linearVelocity = b2RecR_VEC2(ref rdr);
            def.maxVelocityForce = b2RecR_F32(ref rdr);
            def.angularVelocity = b2RecR_F32(ref rdr);
            def.maxVelocityTorque = b2RecR_F32(ref rdr);
            def.linearHertz = b2RecR_F32(ref rdr);
            def.linearDampingRatio = b2RecR_F32(ref rdr);
            def.maxSpringForce = b2RecR_F32(ref rdr);
            def.angularHertz = b2RecR_F32(ref rdr);
            def.angularDampingRatio = b2RecR_F32(ref rdr);
            def.maxSpringTorque = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2MoverJointDef b2RecR_MOVERJOINTDEF(ref B2RecReader rdr)
        {
            B2MoverJointDef def = b2DefaultMoverJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.linearVelocity = b2RecR_VEC2(ref rdr);
            def.maxVelocityForce = b2RecR_VEC2(ref rdr);
            return def;
        }

        internal static B2PogoJointDef b2RecR_POGOJOINTDEF(ref B2RecReader rdr)
        {
            B2PogoJointDef def = b2DefaultPogoJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.normal = b2RecR_VEC2(ref rdr);
            def.hertz = b2RecR_F32(ref rdr);
            def.dampingRatio = b2RecR_F32(ref rdr);
            def.restLength = b2RecR_F32(ref rdr);
            def.maxTensionForce = b2RecR_F32(ref rdr);
            def.maxCompressionForce = b2RecR_F32(ref rdr);
            def.impulse = b2RecR_F32(ref rdr);
            def.velocity = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2PrismaticJointDef b2RecR_PRISMATICJOINTDEF(ref B2RecReader rdr)
        {
            B2PrismaticJointDef def = b2DefaultPrismaticJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.enableSpring = b2RecR_BOOL(ref rdr);
            def.hertz = b2RecR_F32(ref rdr);
            def.dampingRatio = b2RecR_F32(ref rdr);
            def.targetTranslation = b2RecR_F32(ref rdr);
            def.enableLimit = b2RecR_BOOL(ref rdr);
            def.lowerTranslation = b2RecR_F32(ref rdr);
            def.upperTranslation = b2RecR_F32(ref rdr);
            def.enableMotor = b2RecR_BOOL(ref rdr);
            def.maxMotorForce = b2RecR_F32(ref rdr);
            def.motorSpeed = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2RevoluteJointDef b2RecR_REVOLUTEJOINTDEF(ref B2RecReader rdr)
        {
            B2RevoluteJointDef def = b2DefaultRevoluteJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.targetAngle = b2RecR_F32(ref rdr);
            def.enableSpring = b2RecR_BOOL(ref rdr);
            def.hertz = b2RecR_F32(ref rdr);
            def.dampingRatio = b2RecR_F32(ref rdr);
            def.maxSpringTorque = b2RecR_F32(ref rdr);
            def.enableLimit = b2RecR_BOOL(ref rdr);
            def.lowerAngle = b2RecR_F32(ref rdr);
            def.upperAngle = b2RecR_F32(ref rdr);
            def.enableMotor = b2RecR_BOOL(ref rdr);
            def.maxMotorTorque = b2RecR_F32(ref rdr);
            def.motorSpeed = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2WeldJointDef b2RecR_WELDJOINTDEF(ref B2RecReader rdr)
        {
            B2WeldJointDef def = b2DefaultWeldJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.linearHertz = b2RecR_F32(ref rdr);
            def.angularHertz = b2RecR_F32(ref rdr);
            def.linearDampingRatio = b2RecR_F32(ref rdr);
            def.angularDampingRatio = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2MotionLockJointDef b2RecR_MOTIONLOCKJOINTDEF(ref B2RecReader rdr)
        {
            B2MotionLockJointDef def = b2DefaultMotionLockJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.lockLinearX = b2RecR_BOOL(ref rdr);
            def.lockLinearY = b2RecR_BOOL(ref rdr);
            return def;
        }

        internal static B2WheelJointDef b2RecR_WHEELJOINTDEF(ref B2RecReader rdr)
        {
            B2WheelJointDef def = b2DefaultWheelJointDef();
            b2RecR_JointBase(ref rdr, ref def.@base);
            def.enableSpring = b2RecR_BOOL(ref rdr);
            def.hertz = b2RecR_F32(ref rdr);
            def.dampingRatio = b2RecR_F32(ref rdr);
            def.enableLimit = b2RecR_BOOL(ref rdr);
            def.lowerTranslation = b2RecR_F32(ref rdr);
            def.upperTranslation = b2RecR_F32(ref rdr);
            def.enableMotor = b2RecR_BOOL(ref rdr);
            def.maxMotorTorque = b2RecR_F32(ref rdr);
            def.motorSpeed = b2RecR_F32(ref rdr);
            return def;
        }

        internal static B2AABB b2RecR_AABB(ref B2RecReader rdr)
        {
            B2AABB v;
            v.lowerBound = b2RecR_VEC2(ref rdr);
            v.upperBound = b2RecR_VEC2(ref rdr);
            return v;
        }

        internal static B2QueryFilter b2RecR_QUERYFILTER(ref B2RecReader rdr)
        {
            ulong categoryBits = b2RecR_U64(ref rdr);
            ulong maskBits = b2RecR_U64(ref rdr);
            return new B2QueryFilter(categoryBits, maskBits);
        }

        internal static B2ShapeProxy b2RecR_SHAPEPROXY(ref B2RecReader rdr)
        {
            B2ShapeProxy p = new B2ShapeProxy();
            p.count = b2ClampInt(b2RecR_I32(ref rdr), 0, B2_MAX_POLYGON_VERTICES);
            for (int i = 0; i < p.count; ++i)
            {
                p.points[i] = b2RecR_VEC2(ref rdr);
            }

            p.radius = b2RecR_F32(ref rdr);
            return p;
        }

        internal static B2RayResult b2RecR_RAYRESULT(ref B2RecReader rdr)
        {
            B2RayResult v = new B2RayResult();
            v.shapeId = b2RecR_SHAPEID(ref rdr);
            v.point = b2RecR_POSITION(ref rdr);
            v.normal = b2RecR_VEC2(ref rdr);
            v.fraction = b2RecR_F32(ref rdr);
            v.nodeVisits = b2RecR_I32(ref rdr);
            v.leafVisits = b2RecR_I32(ref rdr);
            v.hit = b2RecR_BOOL(ref rdr);
            return v;
        }

        internal static B2PlaneResult b2RecR_PLANERESULT(ref B2RecReader rdr)
        {
            Vector2 normal = b2RecR_VEC2(ref rdr);
            float offset = b2RecR_F32(ref rdr);
            Vector2 point = b2RecR_VEC2(ref rdr);
            bool hit = b2RecR_BOOL(ref rdr);
            return new B2PlaneResult(new B2Plane(normal, offset), point, hit);
        }

        internal static B2TreeStats b2RecR_TREESTATS(ref B2RecReader rdr)
        {
            B2TreeStats v;
            v.nodeVisits = b2RecR_I32(ref rdr);
            v.leafVisits = b2RecR_I32(ref rdr);
            return v;
        }
    }
}
