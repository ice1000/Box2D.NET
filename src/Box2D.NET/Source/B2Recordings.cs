// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Buffers.Binary;
using System.IO;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2Cores;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2Ids;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Mutexes;
using static Box2D.NET.B2RecWriters;
using static Box2D.NET.B2Snapshots;
using static Box2D.NET.B2Worlds;

namespace Box2D.NET
{
    /// <summary>
    /// Record a simulation for later playback. A recording starts with a snapshot of the world, followed by
    /// every call that changes the world, so it can be replayed from any starting state.
    /// Recordings can only be replayed by the same Box2D.NET version and build configuration.
    /// </summary>
    public static class B2Recordings
    {
        // Recording file header magic, 'B2RC'
        internal const uint B2_REC_MAGIC = 0x43523242u;

        // Bump the major version when the format of any record changes
        internal const ushort B2_REC_VERSION_MAJOR = 4;
        internal const ushort B2_REC_VERSION_MINOR = 1;

        internal const int B2_REC_HEADER_SIZE = 32;

        // Buffer helpers

        internal static void b2RecBufAppend(ref B2RecBuffer buf, ReadOnlySpan<byte> bytes)
        {
            // Sizing pass: tally bytes without allocating or copying
            if (buf.countOnly)
            {
                buf.size = checked(buf.size + bytes.Length);
                return;
            }

            bytes.CopyTo(b2RecBufReserve(ref buf, bytes.Length));
        }

        // Grow the buffer by size bytes and return them. The contents are undefined.
        private static Span<byte> b2RecBufReserve(ref B2RecBuffer buf, int size)
        {
            int newSize = checked(buf.size + size);
            if (newSize > buf.capacity)
            {
                // A single array cannot hold more than this
                int newCap = (int)Math.Min(Array.MaxLength, Math.Max(2L * buf.capacity, newSize + 64L));
                Array.Resize(ref buf.data, newCap);
                buf.capacity = newCap;
            }

            Span<byte> span = buf.data.AsSpan(buf.size, size);
            buf.size = newSize;
            return span;
        }

        // Write primitives. Everything is little endian.

        internal static void b2RecW_U8(ref B2RecBuffer buf, byte v)
        {
            b2RecBufReserve(ref buf, 1)[0] = v;
        }

        internal static void b2RecW_U16(ref B2RecBuffer buf, ushort v)
        {
            BinaryPrimitives.WriteUInt16LittleEndian(b2RecBufReserve(ref buf, 2), v);
        }

        internal static void b2RecW_U32(ref B2RecBuffer buf, uint v)
        {
            BinaryPrimitives.WriteUInt32LittleEndian(b2RecBufReserve(ref buf, 4), v);
        }

        internal static void b2RecW_U64(ref B2RecBuffer buf, ulong v)
        {
            BinaryPrimitives.WriteUInt64LittleEndian(b2RecBufReserve(ref buf, 8), v);
        }

        internal static void b2RecW_I32(ref B2RecBuffer buf, int v)
        {
            b2RecW_U32(ref buf, (uint)v);
        }

        internal static void b2RecW_F32(ref B2RecBuffer buf, float v)
        {
            b2RecW_U32(ref buf, BitConverter.SingleToUInt32Bits(v));
        }

        internal static void b2RecW_BOOL(ref B2RecBuffer buf, bool v)
        {
            b2RecW_U8(ref buf, v ? (byte)1 : (byte)0);
        }

        internal static void b2RecW_VEC2(ref B2RecBuffer buf, Vector2 v)
        {
            b2RecW_F32(ref buf, v.X);
            b2RecW_F32(ref buf, v.Y);
        }

        internal static void b2RecW_ROT(ref B2RecBuffer buf, B2Rot v)
        {
            b2RecW_F32(ref buf, v.c);
            b2RecW_F32(ref buf, v.s);
        }

        internal static void b2RecW_XF(ref B2RecBuffer buf, in B2Transform v)
        {
            b2RecW_VEC2(ref buf, v.p);
            b2RecW_ROT(ref buf, v.q);
        }

        internal static void b2RecW_POSITION(ref B2RecBuffer buf, B2Pos v)
        {
            b2RecW_F32(ref buf, v.X);
            b2RecW_F32(ref buf, v.Y);
        }

        internal static void b2RecW_WORLDXF(ref B2RecBuffer buf, in B2WorldTransform v)
        {
            b2RecW_POSITION(ref buf, v.p);
            b2RecW_ROT(ref buf, v.q);
        }

        internal static void b2RecW_WORLDID(ref B2RecBuffer buf, B2WorldId v)
        {
            b2RecW_U32(ref buf, b2StoreWorldId(v));
        }

        internal static void b2RecW_BODYID(ref B2RecBuffer buf, B2BodyId v)
        {
            b2RecW_U64(ref buf, b2StoreBodyId(v));
        }

        internal static void b2RecW_SHAPEID(ref B2RecBuffer buf, B2ShapeId v)
        {
            b2RecW_U64(ref buf, b2StoreShapeId(v));
        }

        internal static void b2RecW_CHAINID(ref B2RecBuffer buf, B2ChainId v)
        {
            b2RecW_U64(ref buf, b2StoreChainId(v));
        }

        internal static void b2RecW_JOINTID(ref B2RecBuffer buf, B2JointId v)
        {
            b2RecW_U64(ref buf, b2StoreJointId(v));
        }

        // Geometry holds no references, so it is written as raw memory

        private static void b2RecW_Raw<T>(ref B2RecBuffer buf, in T v) where T : unmanaged
        {
            b2RecBufAppend(ref buf, MemoryMarshal.AsBytes(MemoryMarshal.CreateReadOnlySpan(in v, 1)));
        }

        internal static void b2RecW_CIRCLE(ref B2RecBuffer buf, in B2Circle v)
        {
            b2RecW_Raw(ref buf, v);
        }

        internal static void b2RecW_CAPSULE(ref B2RecBuffer buf, in B2Capsule v)
        {
            b2RecW_Raw(ref buf, v);
        }

        internal static void b2RecW_SEGMENT(ref B2RecBuffer buf, in B2Segment v)
        {
            b2RecW_Raw(ref buf, v);
        }

        internal static void b2RecW_POLYGON(ref B2RecBuffer buf, in B2Polygon v)
        {
            b2RecW_Raw(ref buf, v);
        }

        internal static void b2RecW_CHAINSEG(ref B2RecBuffer buf, in B2ChainSegment v)
        {
            b2RecW_Raw(ref buf, v);
        }

        internal static void b2RecW_FILTER(ref B2RecBuffer buf, in B2Filter v)
        {
            b2RecW_U64(ref buf, v.categoryBits);
            b2RecW_U64(ref buf, v.maskBits);
            b2RecW_I32(ref buf, v.groupIndex);
        }

        internal static void b2RecW_MATERIAL(ref B2RecBuffer buf, in B2SurfaceMaterial v)
        {
            b2RecW_F32(ref buf, v.friction);
            b2RecW_F32(ref buf, v.restitution);
            b2RecW_F32(ref buf, v.rollingResistance);
            b2RecW_F32(ref buf, v.tangentSpeed);
            b2RecW_U64(ref buf, v.userMaterialId);
            b2RecW_U32(ref buf, v.customColor);
        }

        internal static void b2RecW_MASSDATA(ref B2RecBuffer buf, in B2MassData v)
        {
            b2RecW_F32(ref buf, v.mass);
            b2RecW_VEC2(ref buf, v.center);
            b2RecW_F32(ref buf, v.rotationalInertia);
        }

        internal static void b2RecW_STR(ref B2RecBuffer buf, string s)
        {
            if (s == null)
            {
                b2RecW_U16(ref buf, 0xFFFF);
                return;
            }

            byte[] bytes = Encoding.UTF8.GetBytes(s);
            int length = b2MinInt(bytes.Length, 65534);
            b2RecW_U16(ref buf, (ushort)length);
            b2RecBufAppend(ref buf, bytes.AsSpan(0, length));
        }

        // Def writers. User data and the internal value are not preserved.

        internal static void b2RecW_BODYDEF(ref B2RecBuffer buf, in B2BodyDef v)
        {
            b2RecW_I32(ref buf, (int)v.type);
            b2RecW_POSITION(ref buf, v.position);
            b2RecW_ROT(ref buf, v.rotation);
            b2RecW_VEC2(ref buf, v.linearVelocity);
            b2RecW_F32(ref buf, v.angularVelocity);
            b2RecW_F32(ref buf, v.linearDamping);
            b2RecW_F32(ref buf, v.angularDamping);
            b2RecW_F32(ref buf, v.gravityScale);
            b2RecW_F32(ref buf, v.sleepThreshold);
            b2RecW_F32(ref buf, v.safetyFactor);
            b2RecW_STR(ref buf, v.name);
            // userData: not preserved
            b2RecW_U64(ref buf, 0);
            b2RecW_BOOL(ref buf, v.fixedRotation);
            b2RecW_BOOL(ref buf, v.enableSleep);
            b2RecW_BOOL(ref buf, v.isAwake);
            b2RecW_BOOL(ref buf, v.isBullet);
            b2RecW_BOOL(ref buf, v.isEnabled);
            b2RecW_BOOL(ref buf, v.allowFastRotation);
            b2RecW_BOOL(ref buf, v.enableContactRecycling);
            // internalValue omitted
        }

        internal static void b2RecW_SHAPEDEF(ref B2RecBuffer buf, in B2ShapeDef v)
        {
            // userData: not preserved
            b2RecW_U64(ref buf, 0);
            b2RecW_MATERIAL(ref buf, v.material);
            b2RecW_F32(ref buf, v.density);
            b2RecW_FILTER(ref buf, v.filter);
            b2RecW_BOOL(ref buf, v.enableCustomFiltering);
            b2RecW_BOOL(ref buf, v.isSensor);
            b2RecW_BOOL(ref buf, v.enableSensorEvents);
            b2RecW_BOOL(ref buf, v.enableContactEvents);
            b2RecW_BOOL(ref buf, v.enableHitEvents);
            b2RecW_BOOL(ref buf, v.enablePreSolveEvents);
            b2RecW_BOOL(ref buf, v.invokeContactCreation);
            b2RecW_BOOL(ref buf, v.updateBodyMass);
            // internalValue omitted
        }

        internal static void b2RecW_CHAINDEF(ref B2RecBuffer buf, in B2ChainDef v)
        {
            // userData: not preserved
            b2RecW_U64(ref buf, 0);
            b2RecW_I32(ref buf, v.pointCount);
            for (int i = 0; i < v.pointCount; ++i)
            {
                b2RecW_VEC2(ref buf, v.points[i]);
            }

            b2RecW_VEC2(ref buf, v.ghost1);
            b2RecW_VEC2(ref buf, v.ghost2);
            b2RecW_I32(ref buf, v.materialCount);
            for (int i = 0; i < v.materialCount; ++i)
            {
                b2RecW_MATERIAL(ref buf, v.materials[i]);
            }

            b2RecW_FILTER(ref buf, v.filter);
            b2RecW_BOOL(ref buf, v.isLoop);
            b2RecW_BOOL(ref buf, v.enableSensorEvents);
            // internalValue omitted
        }

        internal static void b2RecW_EXPLOSIONDEF(ref B2RecBuffer buf, in B2ExplosionDef v)
        {
            b2RecW_U64(ref buf, v.maskBits);
            b2RecW_POSITION(ref buf, v.position);
            b2RecW_F32(ref buf, v.radius);
            b2RecW_F32(ref buf, v.falloff);
            b2RecW_F32(ref buf, v.impulsePerLength);
        }

        private static void b2RecW_JointBase(ref B2RecBuffer buf, in B2JointDef @base)
        {
            b2RecW_U64(ref buf, 0); // userData
            b2RecW_BODYID(ref buf, @base.bodyIdA);
            b2RecW_BODYID(ref buf, @base.bodyIdB);
            b2RecW_XF(ref buf, @base.localFrameA);
            b2RecW_XF(ref buf, @base.localFrameB);
            b2RecW_F32(ref buf, @base.forceThreshold);
            b2RecW_F32(ref buf, @base.torqueThreshold);
            b2RecW_F32(ref buf, @base.constraintHertz);
            b2RecW_F32(ref buf, @base.constraintDampingRatio);
            b2RecW_F32(ref buf, @base.drawScale);
            b2RecW_BOOL(ref buf, @base.collideConnected);
        }

        internal static void b2RecW_DISTANCEJOINTDEF(ref B2RecBuffer buf, in B2DistanceJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_F32(ref buf, v.length);
            b2RecW_BOOL(ref buf, v.enableSpring);
            b2RecW_F32(ref buf, v.lowerSpringForce);
            b2RecW_F32(ref buf, v.upperSpringForce);
            b2RecW_F32(ref buf, v.hertz);
            b2RecW_F32(ref buf, v.dampingRatio);
            b2RecW_BOOL(ref buf, v.enableLimit);
            b2RecW_F32(ref buf, v.minLength);
            b2RecW_F32(ref buf, v.maxLength);
            b2RecW_BOOL(ref buf, v.enableMotor);
            b2RecW_F32(ref buf, v.maxMotorForce);
            b2RecW_F32(ref buf, v.motorSpeed);
        }

        internal static void b2RecW_FILTERJOINTDEF(ref B2RecBuffer buf, in B2FilterJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
        }

        internal static void b2RecW_MOTORJOINTDEF(ref B2RecBuffer buf, in B2MotorJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_VEC2(ref buf, v.linearVelocity);
            b2RecW_F32(ref buf, v.maxVelocityForce);
            b2RecW_F32(ref buf, v.angularVelocity);
            b2RecW_F32(ref buf, v.maxVelocityTorque);
            b2RecW_F32(ref buf, v.linearHertz);
            b2RecW_F32(ref buf, v.linearDampingRatio);
            b2RecW_F32(ref buf, v.maxSpringForce);
            b2RecW_F32(ref buf, v.angularHertz);
            b2RecW_F32(ref buf, v.angularDampingRatio);
            b2RecW_F32(ref buf, v.maxSpringTorque);
        }

        internal static void b2RecW_MOVERJOINTDEF(ref B2RecBuffer buf, in B2MoverJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_VEC2(ref buf, v.linearVelocity);
            b2RecW_VEC2(ref buf, v.maxVelocityForce);
        }

        internal static void b2RecW_POGOJOINTDEF(ref B2RecBuffer buf, in B2PogoJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_VEC2(ref buf, v.normal);
            b2RecW_F32(ref buf, v.hertz);
            b2RecW_F32(ref buf, v.dampingRatio);
            b2RecW_F32(ref buf, v.restLength);
            b2RecW_F32(ref buf, v.maxTensionForce);
            b2RecW_F32(ref buf, v.maxCompressionForce);
            b2RecW_F32(ref buf, v.impulse);
            b2RecW_F32(ref buf, v.velocity);
        }

        internal static void b2RecW_PRISMATICJOINTDEF(ref B2RecBuffer buf, in B2PrismaticJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_BOOL(ref buf, v.enableSpring);
            b2RecW_F32(ref buf, v.hertz);
            b2RecW_F32(ref buf, v.dampingRatio);
            b2RecW_F32(ref buf, v.targetTranslation);
            b2RecW_BOOL(ref buf, v.enableLimit);
            b2RecW_F32(ref buf, v.lowerTranslation);
            b2RecW_F32(ref buf, v.upperTranslation);
            b2RecW_BOOL(ref buf, v.enableMotor);
            b2RecW_F32(ref buf, v.maxMotorForce);
            b2RecW_F32(ref buf, v.motorSpeed);
        }

        internal static void b2RecW_REVOLUTEJOINTDEF(ref B2RecBuffer buf, in B2RevoluteJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_F32(ref buf, v.targetAngle);
            b2RecW_BOOL(ref buf, v.enableSpring);
            b2RecW_F32(ref buf, v.hertz);
            b2RecW_F32(ref buf, v.dampingRatio);
            b2RecW_F32(ref buf, v.maxSpringTorque);
            b2RecW_BOOL(ref buf, v.enableLimit);
            b2RecW_F32(ref buf, v.lowerAngle);
            b2RecW_F32(ref buf, v.upperAngle);
            b2RecW_BOOL(ref buf, v.enableMotor);
            b2RecW_F32(ref buf, v.maxMotorTorque);
            b2RecW_F32(ref buf, v.motorSpeed);
        }

        internal static void b2RecW_WELDJOINTDEF(ref B2RecBuffer buf, in B2WeldJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_F32(ref buf, v.linearHertz);
            b2RecW_F32(ref buf, v.angularHertz);
            b2RecW_F32(ref buf, v.linearDampingRatio);
            b2RecW_F32(ref buf, v.angularDampingRatio);
        }

        internal static void b2RecW_MOTIONLOCKJOINTDEF(ref B2RecBuffer buf, in B2MotionLockJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_BOOL(ref buf, v.lockLinearX);
            b2RecW_BOOL(ref buf, v.lockLinearY);
        }

        internal static void b2RecW_WHEELJOINTDEF(ref B2RecBuffer buf, in B2WheelJointDef v)
        {
            b2RecW_JointBase(ref buf, v.@base);
            b2RecW_BOOL(ref buf, v.enableSpring);
            b2RecW_F32(ref buf, v.hertz);
            b2RecW_F32(ref buf, v.dampingRatio);
            b2RecW_BOOL(ref buf, v.enableLimit);
            b2RecW_F32(ref buf, v.lowerTranslation);
            b2RecW_F32(ref buf, v.upperTranslation);
            b2RecW_BOOL(ref buf, v.enableMotor);
            b2RecW_F32(ref buf, v.maxMotorTorque);
            b2RecW_F32(ref buf, v.motorSpeed);
        }

        internal static void b2RecW_AABB(ref B2RecBuffer buf, in B2AABB v)
        {
            b2RecW_VEC2(ref buf, v.lowerBound);
            b2RecW_VEC2(ref buf, v.upperBound);
        }

        internal static void b2RecW_QUERYFILTER(ref B2RecBuffer buf, in B2QueryFilter v)
        {
            b2RecW_U64(ref buf, v.categoryBits);
            b2RecW_U64(ref buf, v.maskBits);
        }

        internal static void b2RecW_SHAPEPROXY(ref B2RecBuffer buf, in B2ShapeProxy v)
        {
            int count = b2ClampInt(v.count, 0, B2_MAX_POLYGON_VERTICES);
            b2RecW_I32(ref buf, count);
            for (int i = 0; i < count; ++i)
            {
                b2RecW_VEC2(ref buf, v.points[i]);
            }

            b2RecW_F32(ref buf, v.radius);
        }

        internal static void b2RecW_RAYRESULT(ref B2RecBuffer buf, B2RayResult v)
        {
            b2RecW_SHAPEID(ref buf, v.shapeId);
            b2RecW_POSITION(ref buf, v.point);
            b2RecW_VEC2(ref buf, v.normal);
            b2RecW_F32(ref buf, v.fraction);
            b2RecW_I32(ref buf, v.nodeVisits);
            b2RecW_I32(ref buf, v.leafVisits);
            b2RecW_BOOL(ref buf, v.hit);
        }

        internal static void b2RecW_PLANERESULT(ref B2RecBuffer buf, in B2PlaneResult v)
        {
            b2RecW_VEC2(ref buf, v.plane.normal);
            b2RecW_F32(ref buf, v.plane.offset);
            b2RecW_VEC2(ref buf, v.point);
            b2RecW_BOOL(ref buf, v.hit);
        }

        internal static void b2RecW_TREESTATS(ref B2RecBuffer buf, B2TreeStats v)
        {
            b2RecW_I32(ref buf, v.nodeVisits);
            b2RecW_I32(ref buf, v.leafVisits);
        }

        // Query recording. The hits go into a per query buffer that is committed as one record.

        // Write the hit count placeholder, must follow the query arguments
        internal static void b2RecQueryReserveCount(B2RecQueryWriter w)
        {
            w.countOffset = w.buf.size;
            b2RecW_U32(ref w.buf, 0);
        }

        internal static void b2RecQueryPatchCount(B2RecQueryWriter w)
        {
            BinaryPrimitives.WriteInt32LittleEndian(w.buf.data.AsSpan(w.countOffset, 4), w.hitCount);
        }

        // Concurrent query commits are serialized so records never interleave in the shared buffer
        internal static void b2RecCommitRecord(B2Recording rec, B2RecOp opcode, in B2RecBuffer payload)
        {
            b2LockMutex(ref rec.mutex);
            b2RecBeginRecord(rec, opcode);
            b2RecBufAppend(ref rec.buffer, payload.AsSpan());
            b2RecEndRecord(rec);
            b2UnlockMutex(ref rec.mutex);
        }

        // Recording trampolines: replace the user callback so hits are captured along with the user's answer

        internal static bool b2RecOverlapTrampoline(B2ShapeId id, object context)
        {
            B2RecQueryWriter w = (B2RecQueryWriter)context;
            bool ret = w.overlapFcn(id, w.userContext);
            b2RecW_SHAPEID(ref w.buf, id);
            b2RecW_BOOL(ref w.buf, ret);
            w.hitCount += 1;
            return ret;
        }

        internal static float b2RecCastTrampoline<T>(B2ShapeId id, B2Pos point, Vector2 normal, float fraction, ref B2RecCastWriter<T> w) where T : class
        {
            float ret = w.castFcn(id, point, normal, fraction, ref w.castContext);
            b2RecW_SHAPEID(ref w.buf, id);
            b2RecW_POSITION(ref w.buf, point);
            b2RecW_VEC2(ref w.buf, normal);
            b2RecW_F32(ref w.buf, fraction);
            b2RecW_F32(ref w.buf, ret);
            w.hitCount += 1;
            return ret;
        }

        internal static bool b2RecPlaneTrampoline(B2ShapeId id, ref B2PlaneResult plane, object context)
        {
            B2RecQueryWriter w = (B2RecQueryWriter)context;

            // The user receives the plane by reference, so keep what the engine computed
            B2PlaneResult recorded = plane;
            bool ret = w.planeFcn(id, ref plane, w.userContext);
            b2RecW_SHAPEID(ref w.buf, id);
            b2RecW_PLANERESULT(ref w.buf, recorded);
            b2RecW_BOOL(ref w.buf, ret);
            w.hitCount += 1;
            return ret;
        }

        // Record framing: [u8 opcode][u24 payload size][payload]. The caller holds the mutex.

        internal static void b2RecBeginRecord(B2Recording rec, B2RecOp opcode)
        {
            b2RecW_U8(ref rec.buffer, (byte)opcode);

            // Make space to hold a 24-bit payload size, which isn't known until b2RecEndRecord is called.
            rec.recordStart = rec.buffer.size;
            b2RecBufReserve(ref rec.buffer, 3);
        }

        internal static void b2RecEndRecord(B2Recording rec)
        {
            // Compute the final payload size and record it in the 24-bit space reserved right after the opcode.
            int payloadSize = rec.buffer.size - rec.recordStart - 3;
            B2_ASSERT(payloadSize >= 0 && payloadSize < (1 << 24));
            Span<byte> p = rec.buffer.data.AsSpan(rec.recordStart, 3);
            p[0] = (byte)payloadSize;
            p[1] = (byte)(payloadSize >> 8);
            p[2] = (byte)(payloadSize >> 16);
        }

        // Lifecycle

        /// <summary>
        /// Create a recording buffer. The buffer grows on demand.
        /// @param byteCapacity pre-sizes the buffer to avoid reallocations during a known-length session. Pass 0
        /// for a small default.
        /// @return A recording handle, released with b2DestroyRecording
        /// </summary>
        public static B2Recording b2CreateRecording(int byteCapacity)
        {
            B2Recording rec = new B2Recording();
            rec.buffer.capacity = byteCapacity > 0 ? byteCapacity : 65536;
            rec.buffer.data = new byte[rec.buffer.capacity];
            rec.mutex = b2CreateMutex();
            return rec;
        }

        /// <summary>
        /// Destroy a recording buffer and release its memory. Stop recording first.
        /// </summary>
        public static void b2DestroyRecording(B2Recording recording)
        {
            if (recording == null)
            {
                return;
            }

            recording.buffer = new B2RecBuffer();
            b2DestroyMutex(ref recording.mutex);
        }

        /// <summary>
        /// Get the recorded bytes, for saving to a file or transmitting. This is the internal buffer, only the
        /// first b2Recording_GetSize bytes are valid. Valid until the next recorded call or b2DestroyRecording.
        /// </summary>
        public static byte[] b2Recording_GetData(B2Recording recording)
        {
            return recording.buffer.data;
        }

        /// <summary>
        /// Get the number of recorded bytes.
        /// </summary>
        public static int b2Recording_GetSize(B2Recording recording)
        {
            return recording.buffer.size;
        }

        // Fold one step's world bounds into the running union the recorder writes out at stop.
        internal static void b2RecAccumulateBounds(B2Recording rec, in B2AABB bounds)
        {
            rec.accumulatedBounds = rec.haveBounds ? b2AABB_Union(rec.accumulatedBounds, bounds) : bounds;
            rec.haveBounds = true;
        }

        internal static void b2StartRecordingIntoBuffer(B2World world, B2Recording recording)
        {
            // Reset so a recording handle can be reused for a fresh session
            recording.buffer.size = 0;
            recording.recordStart = 0;
            recording.haveBounds = false;

            // Serialize the live world into a blob that follows the header and seeds replay.
            B2RecBuffer blob = new B2RecBuffer();
            b2SerializeWorld(world, ref blob);

            B2RecHeader hdr = new B2RecHeader();
            hdr.magic = B2_REC_MAGIC;
            hdr.versionMajor = B2_REC_VERSION_MAJOR;
            hdr.versionMinor = B2_REC_VERSION_MINOR;
            hdr.lengthScale = b2GetLengthUnitsPerMeter();
            hdr.pointerWidth = (byte)IntPtr.Size;
            hdr.bigEndian = BitConverter.IsLittleEndian ? (byte)0 : (byte)1;
            hdr.validationEnabled = B2_ENABLE_VALIDATION ? (byte)1 : (byte)0;
            hdr.snapshotSize = (ulong)blob.size;
            B2_ASSERT(Unsafe.SizeOf<B2RecHeader>() == B2_REC_HEADER_SIZE);
            b2RecW_Raw(ref recording.buffer, hdr);
            b2RecBufAppend(ref recording.buffer, blob.AsSpan());

            world.recording = recording;

            // Seed the bounds with the snapshot state so frame 0 is framed even if nothing moves
            if (b2ComputeWorldBounds(world, out B2AABB seed))
            {
                b2RecAccumulateBounds(recording, seed);
            }

            // Anchor the recorded state hash so replay verifies the blob deserialized to the same world.
            B2WorldId worldId = new B2WorldId((ushort)(world.worldId + 1), world.generation);
            b2RecWrite_StateHash(recording, worldId, b2HashWorldState(world));
        }

        internal static void b2StopRecordingInternal(B2World world)
        {
            if (world.recording == null)
            {
                return;
            }

            B2Recording rec = world.recording;
            world.recording = null;

            // Stash the accumulated bounds so a viewer can frame the whole motion at open time. Sits in
            // the op stream ahead of the end marker.
            b2RecWrite_RecordingBounds(rec, rec.haveBounds ? rec.accumulatedBounds : new B2AABB());

            // Write DestroyWorld so the buffer is self-contained, an end marker the viewer reads. The
            // buffer and handle belong to the user, released with b2DestroyRecording.
            b2RecWrite_DestroyWorld(rec, new B2WorldId((ushort)(world.worldId + 1), world.generation));
        }

        // Convenience file I/O. The library never opens files while recording.

        /// <summary>
        /// Save a recording buffer to a file. Convenience wrapper over your own file I/O.
        /// @return false if the file could not be written
        /// </summary>
        public static bool b2Recording_SaveToFile(B2Recording recording, string path)
        {
            if (recording == null || path == null)
            {
                return false;
            }

            try
            {
                using FileStream file = new FileStream(path, FileMode.Create, FileAccess.Write);
                file.Write(recording.buffer.AsSpan());
                return true;
            }
            catch (Exception e) when (b2IsFileException(e))
            {
                return false;
            }
        }

        /// <summary>
        /// Load a recording from a file into a new recording buffer. Convenience wrapper over your own file I/O.
        /// Destroy the result with b2DestroyRecording.
        /// @return null if the file is missing, unreadable, or not a recording
        /// </summary>
        public static B2Recording b2CreateRecordingFromFile(string path)
        {
            if (path == null)
            {
                return null;
            }

            byte[] data;
            try
            {
                data = File.ReadAllBytes(path);
            }
            catch (Exception e) when (b2IsFileException(e))
            {
                return null;
            }

            // Validate the size and magic so a wrong file fails at load instead of deep in the player
            if (data.Length < B2_REC_HEADER_SIZE || MemoryMarshal.Read<B2RecHeader>(data).magic != B2_REC_MAGIC)
            {
                return null;
            }

            B2Recording rec = new B2Recording();
            rec.buffer.data = data;
            rec.buffer.capacity = data.Length;
            rec.buffer.size = data.Length;
            rec.mutex = b2CreateMutex();
            return rec;
        }

        private static bool b2IsFileException(Exception e)
        {
            return e is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException;
        }

        // Deterministic hash over all body transforms and velocities.
        // Called by both recorder and replayer to verify simulation reproduces exactly.
        public static ulong b2HashWorldState(B2World world)
        {
            const ulong prime = 1099511628211ul;
            ulong hash = 14695981039346656037ul;

            void Mix(float f)
            {
                hash = (hash ^ BitConverter.SingleToUInt32Bits(f)) * prime;
            }

            int bodyCount = world.bodies.count;
            for (int i = 0; i < bodyCount; ++i)
            {
                B2Body body = world.bodies.data[i];
                if (body.id != i)
                {
                    // Free or never-used slot
                    continue;
                }

                ref B2BodySim sim = ref b2GetBodySim(world, body);
                Mix(sim.transform.p.X);
                Mix(sim.transform.p.Y);
                Mix(sim.transform.q.c);
                Mix(sim.transform.q.s);

                ref B2BodyState state = ref b2GetBodyState(world, body, out bool awake);
                if (awake)
                {
                    Mix(state.linearVelocity.X);
                    Mix(state.linearVelocity.Y);
                    Mix(state.angularVelocity);
                }
            }

            return hash;
        }
    }
}
