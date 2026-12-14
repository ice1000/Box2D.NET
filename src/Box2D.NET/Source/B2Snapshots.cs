// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;
using static Box2D.NET.B2Arrays;
using static Box2D.NET.B2BitSets;
using static Box2D.NET.B2Buffers;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2ConstraintGraphs;
using static Box2D.NET.B2Cores;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2DynamicTrees;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2Tables;
using static Box2D.NET.B2Types;
using static Box2D.NET.B2Worlds;

namespace Box2D.NET
{
    /// <summary>
    /// World snapshots. An image holds the complete simulation state of a world at a step boundary. Images are
    /// not portable: they can only be read by the same Box2D.NET version and build configuration that wrote
    /// them, and they are not compatible with images written by the C version.
    /// </summary>
    public static class B2Snapshots
    {
        // 'CNS2', differs from the C magic because the structure layouts differ
        private const uint B2_SNAP_MAGIC = 0x32534E43u;

        // Bump this if any of the data structures below get modified. The layout hash only catches
        // size changes.
        private const uint B2_SNAP_VERSION = 15u;

        // Header flag bits
        private const uint B2_SNAP_FLAG_VALIDATION = 0x1u; // image was built with validation, only used for diagnostics
        private const uint B2_SNAP_FLAG_DOUBLE_PRECISION = 0x2u; // image was built with double precision world positions

        // Validation fields change the layout of a contact, see b2SnapContactSim
#if DEBUG
        internal const bool B2_ENABLE_VALIDATION = true;
#else
        internal const bool B2_ENABLE_VALIDATION = false;
#endif

        // Snapshot image header, written at offset 0
        private struct B2SnapHeader
        {
            public uint magic;
            public uint version;
            public uint layoutHash;
            public uint flags; // B2_SNAP_FLAG_*, keeps 16-byte alignment
        }

        private delegate void b2SnapVisitFcn<T>(ref B2SnapStream s, T value);

        // Per element visitors. Host user data is host wiring, not simulation state, so it is never written and
        // reads back empty. Any new field must be added here.

        internal static void b2SnapBody(ref B2SnapStream s, B2Body body)
        {
            s.Raw(ref body.setIndex);
            s.Raw(ref body.localIndex);
            s.Raw(ref body.headContactKey);
            s.Raw(ref body.contactCount);
            s.Raw(ref body.headShapeId);
            s.Raw(ref body.shapeCount);
            s.Raw(ref body.headChainId);
            s.Raw(ref body.headJointKey);
            s.Raw(ref body.jointCount);
            s.Raw(ref body.islandId);
            s.Raw(ref body.islandIndex);
            s.Raw(ref body.mass);
            s.Raw(ref body.inertia);
            s.Raw(ref body.sleepThreshold);
            s.Raw(ref body.sleepTime);
            s.Raw(ref body.safetyFactor);
            s.Raw(ref body.bodyMoveIndex);
            s.Raw(ref body.id);
            s.Raw(ref body.flags);
            s.Raw(ref body.type);
            s.Raw(ref body.generation);
            s.String(ref body.name);
        }

        internal static void b2SnapBodySim(ref B2SnapStream s, B2BodySim sim)
        {
            s.Raw(ref sim.transform);
            s.Raw(ref sim.center);
            s.Raw(ref sim.rotation0);
            s.Raw(ref sim.center0);
            s.Raw(ref sim.localCenter);
            s.Raw(ref sim.force);
            s.Raw(ref sim.torque);
            s.Raw(ref sim.invMass);
            s.Raw(ref sim.invInertia);
            s.Raw(ref sim.minExtent);
            s.Raw(ref sim.maxExtent);
            s.Raw(ref sim.linearDamping);
            s.Raw(ref sim.angularDamping);
            s.Raw(ref sim.gravityScale);
            s.Raw(ref sim.bodyId);
            s.Raw(ref sim.flags);
        }

        internal static void b2SnapShape(ref B2SnapStream s, B2Shape shape)
        {
            s.Raw(ref shape.id);
            s.Raw(ref shape.bodyId);
            s.Raw(ref shape.prevShapeId);
            s.Raw(ref shape.nextShapeId);
            s.Raw(ref shape.sensorIndex);
            s.Raw(ref shape.type);
            s.Raw(ref shape.material);
            s.Raw(ref shape.density);
            s.Raw(ref shape.aabbMargin);
            s.Raw(ref shape.aabb);
            s.Raw(ref shape.localCentroid);
            s.Raw(ref shape.proxyKey);
            s.Raw(ref shape.filter);
            s.Raw(ref shape.us);
            s.Raw(ref shape.generation);
            s.Raw(ref shape.enableSensorEvents);
            s.Raw(ref shape.enableContactEvents);
            s.Raw(ref shape.enableCustomFiltering);
            s.Raw(ref shape.enableHitEvents);
            s.Raw(ref shape.enablePreSolveEvents);
        }

        internal static void b2SnapContact(ref B2SnapStream s, B2Contact contact)
        {
            s.Raw(ref contact.edges);
            s.Raw(ref contact.islandId);
            s.Raw(ref contact.islandIndex);
            s.Raw(ref contact.setIndex);
            s.Raw(ref contact.colorIndex);
            s.Raw(ref contact.localIndex);
            s.Raw(ref contact.shapeIdA);
            s.Raw(ref contact.shapeIdB);
            s.Raw(ref contact.contactId);
            s.Raw(ref contact.flags);
            s.Raw(ref contact.generation);
        }

        internal static void b2SnapContactSim(ref B2SnapStream s, B2ContactSim sim)
        {
            s.Raw(ref sim.contactId);
            s.Raw(ref sim.cachedRotationA);
            s.Raw(ref sim.cachedRotationB);
            s.Raw(ref sim.cachedRelativePose);
#if DEBUG
            s.Raw(ref sim.bodyIdA);
            s.Raw(ref sim.bodyIdB);
#endif
            s.Raw(ref sim.encodedBodySimA);
            s.Raw(ref sim.encodedBodySimB);
            s.Raw(ref sim.shapeIdA);
            s.Raw(ref sim.shapeIdB);
            s.Raw(ref sim.invMassA);
            s.Raw(ref sim.invIA);
            s.Raw(ref sim.invMassB);
            s.Raw(ref sim.invIB);
            s.Raw(ref sim.manifold);
            s.Raw(ref sim.friction);
            s.Raw(ref sim.restitution);
            s.Raw(ref sim.rollingResistance);
            s.Raw(ref sim.tangentSpeed);
            s.Raw(ref sim.simFlags);
            s.Raw(ref sim.cache);
        }

        internal static void b2SnapJoint(ref B2SnapStream s, B2Joint joint)
        {
            s.Raw(ref joint.setIndex);
            s.Raw(ref joint.colorIndex);
            s.Raw(ref joint.localIndex);
            s.Raw(ref joint.edges);
            s.Raw(ref joint.jointId);
            s.Raw(ref joint.islandId);
            s.Raw(ref joint.islandIndex);
            s.Raw(ref joint.drawScale);
            s.Raw(ref joint.type);
            s.Raw(ref joint.generation);
            s.Raw(ref joint.collideConnected);
        }

        internal static void b2SnapJointSim(ref B2SnapStream s, B2JointSim sim)
        {
            s.Raw(ref sim.jointId);
            s.Raw(ref sim.bodyIdA);
            s.Raw(ref sim.bodyIdB);
            s.Raw(ref sim.type);
            s.Raw(ref sim.localFrameA);
            s.Raw(ref sim.localFrameB);
            s.Raw(ref sim.invMassA);
            s.Raw(ref sim.invMassB);
            s.Raw(ref sim.invIA);
            s.Raw(ref sim.invIB);
            s.Raw(ref sim.constraintHertz);
            s.Raw(ref sim.constraintDampingRatio);
            s.Raw(ref sim.constraintSoftness);
            s.Raw(ref sim.forceThreshold);
            s.Raw(ref sim.torqueThreshold);
            s.Raw(ref sim.uj);
        }

        internal static void b2SnapIslandSim(ref B2SnapStream s, B2IslandSim sim)
        {
            s.Raw(ref sim.islandId);
        }

        internal static void b2SnapContactLink(ref B2SnapStream s, B2ContactLink link)
        {
            s.Raw(ref link.contactId);
            s.Raw(ref link.bodyIdA);
            s.Raw(ref link.bodyIdB);
        }

        internal static void b2SnapJointLink(ref B2SnapStream s, B2JointLink link)
        {
            s.Raw(ref link.jointId);
            s.Raw(ref link.bodyIdA);
            s.Raw(ref link.bodyIdB);
        }

        // Solver set: setIndex + 5 arrays
        internal static void b2SnapSolverSet(ref B2SnapStream s, B2SolverSet set)
        {
            s.Raw(ref set.setIndex);
            b2SnapObjectArray(ref s, ref set.bodySims, b2SnapBodySim);
            b2SnapPodArray(ref s, ref set.bodyStates);
            b2SnapObjectArray(ref s, ref set.jointSims, b2SnapJointSim);
            b2SnapObjectArray(ref s, ref set.contactSims, b2SnapContactSim);
            b2SnapObjectArray(ref s, ref set.islandSims, b2SnapIslandSim);
        }

        internal static void b2SnapChain(ref B2SnapStream s, B2ChainShape chain)
        {
            s.Raw(ref chain.id);
            s.Raw(ref chain.bodyId);
            s.Raw(ref chain.nextChainId);
            s.Raw(ref chain.segmentCount);
            s.Raw(ref chain.generation);

            // Only live slots hold shape indices. A partial read leaves id as 0, which is a valid slot value.
            if (s.ok == false || chain.id == B2_NULL_INDEX)
            {
                return;
            }

            if (s.writing == false)
            {
                if (s.CheckCount(chain.segmentCount, sizeof(int), sizeof(int)) == false)
                {
                    return;
                }

                chain.shapeIndices = b2AllocZeroInit<int>(chain.segmentCount);
            }

            s.RawSpan(chain.shapeIndices, chain.segmentCount);
        }

        internal static void b2SnapSensor(ref B2SnapStream s, B2Sensor sensor)
        {
            s.Raw(ref sensor.shapeId);
            b2SnapPodArray(ref s, ref sensor.hits);
            b2SnapPodArray(ref s, ref sensor.overlaps1);
            b2SnapPodArray(ref s, ref sensor.overlaps2);
        }

        internal static void b2SnapIsland(ref B2SnapStream s, B2Island island)
        {
            s.Raw(ref island.setIndex);
            s.Raw(ref island.localIndex);
            s.Raw(ref island.islandId);
            s.Raw(ref island.constraintRemoveCount);
            b2SnapPodArray(ref s, ref island.bodies);
            b2SnapObjectArray(ref s, ref island.contacts, b2SnapContactLink);
            b2SnapObjectArray(ref s, ref island.joints, b2SnapJointLink);
        }

        // Array of values that hold no references: count then raw bytes
        private static void b2SnapPodArray<T>(ref B2SnapStream s, ref B2Array<T> array) where T : unmanaged
        {
            int count = array.count;
            s.Raw(ref count);

            if (s.writing == false)
            {
                int elementSize = Unsafe.SizeOf<T>();
                if (s.CheckCount(count, elementSize, elementSize) == false)
                {
                    return;
                }

                b2Array_Resize(ref array, count);
            }

            s.RawSpan(array.data, count);
        }

        // Array of objects: count then every element in turn
        private static void b2SnapObjectArray<T>(ref B2SnapStream s, ref B2Array<T> array, b2SnapVisitFcn<T> visit) where T : class, new()
        {
            int count = array.count;
            s.Raw(ref count);

            if (s.writing == false)
            {
                if (s.CheckCount(count, IntPtr.Size, B2SnapSize<T>.Get(visit)) == false)
                {
                    return;
                }

                // Elements are always new so that nothing is shared with the state being replaced
                if (array.capacity < count)
                {
                    b2Array_Destroy(ref array);
                    array = b2Array_Create<T>(count);
                }
                else
                {
                    for (int i = 0; i < count; ++i)
                    {
                        array.data[i] = new T();
                    }
                }

                array.count = count;
            }

            for (int i = 0; i < count; ++i)
            {
                visit(ref s, array.data[i]);
            }
        }

        // Serialized size of a default element. This is the smallest possible element because names and nested
        // arrays only add to it.
        private static class B2SnapSize<T> where T : class, new()
        {
            private static int s_size;

            internal static int Get(b2SnapVisitFcn<T> visit)
            {
                if (s_size == 0)
                {
                    B2RecBuffer counter = new B2RecBuffer();
                    counter.countOnly = true;
                    B2SnapStream s = new B2SnapStream(counter);
                    visit(ref s, new T());

                    // A default chain looks live but has no segments, so it has the size of a free slot
                    s_size = s.buffer.size;
                }

                return s_size;
            }
        }

        // Layout hash seeds from everything in the image, plus key constants. Re-purposing or swapping
        // fields might not change the hash
        private static uint b2ComputeLayoutHash()
        {
            // FNV-1a hash
            uint h = 2166136261u;

            void Mix(int x)
            {
                h ^= (uint)x;
                h *= 16777619u;
            }

            Mix(B2SnapSize<B2Body>.Get(b2SnapBody));
            Mix(B2SnapSize<B2BodySim>.Get(b2SnapBodySim));
            Mix(Unsafe.SizeOf<B2BodyState>());
            Mix(B2SnapSize<B2Shape>.Get(b2SnapShape));
            Mix(B2SnapSize<B2ChainShape>.Get(b2SnapChain));
            Mix(B2SnapSize<B2Contact>.Get(b2SnapContact));
            Mix(B2SnapSize<B2ContactSim>.Get(b2SnapContactSim));
            Mix(B2SnapSize<B2Joint>.Get(b2SnapJoint));
            Mix(B2SnapSize<B2JointSim>.Get(b2SnapJointSim));
            Mix(B2SnapSize<B2Island>.Get(b2SnapIsland));
            Mix(B2SnapSize<B2IslandSim>.Get(b2SnapIslandSim));
            Mix(B2SnapSize<B2ContactLink>.Get(b2SnapContactLink));
            Mix(B2SnapSize<B2JointLink>.Get(b2SnapJointLink));
            Mix(B2SnapSize<B2Sensor>.Get(b2SnapSensor));
            Mix(B2SnapSize<B2SolverSet>.Get(b2SnapSolverSet));
            Mix(Unsafe.SizeOf<B2Visitor>());
            Mix(Unsafe.SizeOf<B2TreeNode>());
            Mix(Unsafe.SizeOf<B2TreeProxy>());
            Mix(Unsafe.SizeOf<B2SetItem>());
            Mix(Unsafe.SizeOf<B2SurfaceMaterial>());
            Mix(Unsafe.SizeOf<B2Capacity>());
            Mix(B2_GRAPH_COLOR_COUNT);
            Mix((int)B2BodyType.b2_bodyTypeCount);
            return h;
        }

        // Id pool: nextIndex + freeArray
        private static void b2SnapIdPool(ref B2SnapStream s, B2IdPool pool)
        {
            s.Raw(ref pool.nextIndex);
            b2SnapPodArray(ref s, ref pool.freeArray);
        }

        // BitSet: blockCount + raw words
        private static void b2SnapBitSet(ref B2SnapStream s, ref B2BitSet bitSet)
        {
            int blockCount = bitSet.blockCount;
            s.Raw(ref blockCount);

            if (s.writing == false)
            {
                bool valid = s.CheckCount(blockCount, sizeof(ulong), sizeof(ulong));
                b2DestroyBitSet(ref bitSet);
                if (valid == false)
                {
                    return;
                }

                // Always keep bits non-null so that growing a bit set with no blocks has a buffer to grow from
                bitSet.blockCapacity = b2MaxInt(blockCount, 1);
                bitSet.bits = b2AllocZeroInit<ulong>(bitSet.blockCapacity);
                bitSet.blockCount = blockCount;
            }

            s.RawSpan(bitSet.bits, blockCount);
        }

        // HashSet (pairSet): raw items at full capacity, probe order depends on it
        private static void b2SnapHashSet(ref B2SnapStream s, ref B2HashSet set)
        {
            int capacity = set.capacity;
            uint count = set.count;
            s.Raw(ref capacity);
            s.Raw(ref count);

            if (s.writing == false)
            {
                // Probing masks with capacity-1, so capacity must be a power of two and count can't exceed it.
                // (capacity & (capacity-1)) == 0 also accepts 0
                int itemSize = Unsafe.SizeOf<B2SetItem>();
                if (s.CheckCount(capacity, itemSize, itemSize) && ((capacity & (capacity - 1)) != 0 || count > (uint)capacity))
                {
                    s.ok = false;
                }

                b2DestroySet(ref set);
                if (s.ok == false)
                {
                    return;
                }

                set.items = capacity > 0 ? b2AllocZeroInit<B2SetItem>(capacity) : null;
                set.capacity = capacity;
                set.count = count;
            }

            s.RawSpan(set.items, capacity);
        }

        private static void b2SnapTree(ref B2SnapStream s, B2DynamicTree tree)
        {
            int nodeEnd = tree.nodeEnd;
            int nodeCapacity = tree.nodeCapacity;
            int pairFreeList = tree.pairFreeList;
            int proxyCount = tree.proxyCount;
            int proxyCapacity = tree.proxyCapacity;
            int proxyFreeList = tree.proxyFreeList;
            int ordered = tree.dfsOrdered ? 1 : 0;

            s.Raw(ref nodeEnd);
            s.Raw(ref nodeCapacity);
            s.Raw(ref pairFreeList);
            s.Raw(ref proxyCount);
            s.Raw(ref proxyCapacity);
            s.Raw(ref proxyFreeList);
            s.Raw(ref ordered);

            if (s.writing == false)
            {
                if (nodeEnd < 2 || (nodeEnd & 1) != 0 || nodeCapacity < nodeEnd ||
                    proxyCount < 0 || proxyCapacity < 1 || proxyCapacity < proxyCount)
                {
                    s.ok = false;
                }

                // Stream bounds against what is actually written
                int nodeSize = Unsafe.SizeOf<B2TreeNode>();
                int proxySize = Unsafe.SizeOf<B2TreeProxy>();
                s.CheckCount(nodeEnd, nodeSize, nodeSize + sizeof(int));
                s.CheckCount(proxyCapacity, proxySize, proxySize);

                // Free what the shell or a live world holds, rebuild scratch included. Destroy clears every
                // field the image does not carry.
                b2DestroyDynamicTreeInternal(tree);

                if (s.ok == false)
                {
                    // Leave a valid empty tree so the shell can still be destroyed
                    b2CreateDynamicTreeInternal(tree, 0);
                    return;
                }

                // This is just an allocation hint and the exact value doesn't matter.
                nodeCapacity = b2MinInt(nodeCapacity, 2 * nodeEnd);

                tree.nodeEnd = nodeEnd;
                tree.nodeCapacity = nodeCapacity;
                tree.pairFreeList = pairFreeList;
                tree.proxyCount = proxyCount;
                tree.proxyCapacity = proxyCapacity;
                tree.proxyFreeList = proxyFreeList;
                tree.dfsOrdered = ordered != 0;

                tree.nodes = b2AllocZeroInit<B2TreeNode>(nodeCapacity);
                tree.parents = b2AllocZeroInit<int>(nodeCapacity);
                tree.proxies = b2AllocZeroInit<B2TreeProxy>(proxyCapacity);
            }

            s.RawSpan(tree.nodes, nodeEnd);
            s.RawSpan(tree.parents, nodeEnd);
            s.RawSpan(tree.proxies, proxyCapacity);
        }

        // Graph color: bodySet + contactSims + jointSims (overflow color has no bodySet)
        private static void b2SnapGraphColor(ref B2SnapStream s, ref B2GraphColor color, bool isOverflow)
        {
            if (isOverflow == false)
            {
                b2SnapBitSet(ref s, ref color.bodySet);
            }

            // The wide and overflow constraints are transient
            b2SnapObjectArray(ref s, ref color.contactSims, b2SnapContactSim);
            b2SnapObjectArray(ref s, ref color.jointSims, b2SnapJointSim);
        }

        // World scalar config (simulation settings only, no runtime/shell fields)
        // Only simulation scalars belong here, never host or worker state (workerCount,
        // scheduler, callbacks, user data). b2World_RestoreFromSnapshot relies on that so an in-place
        // restore preserves the live world's wiring.
        private static void b2SnapWorldConfig(ref B2SnapStream s, B2World world)
        {
            s.Raw(ref world.gravity);
            s.Raw(ref world.hitEventThreshold);
            s.Raw(ref world.restitutionThreshold);
            s.Raw(ref world.restitutionIterations);
            s.Raw(ref world.maxLinearSpeed);
            s.Raw(ref world.contactSpeed);
            s.Raw(ref world.contactHertz);
            s.Raw(ref world.contactDampingRatio);
            s.Raw(ref world.contactRecycleDistance);
            s.Raw(ref world.stepIndex);
            s.Raw(ref world.splitIslandId);

            // Step scaling cached for the force/torque reporting getters, which run between steps
            s.Raw(ref world.inv_h);
            s.Raw(ref world.inv_dt);

            // End-event double-buffer parity, so the first post-restore event query reads the right half
            s.Raw(ref world.endEventArrayIndex);

            s.Raw(ref world.maxCapacity);
            s.Raw(ref world.enableSleep);
            s.Raw(ref world.enableWarmStarting);
            s.Raw(ref world.enableContinuous);
            s.Raw(ref world.enableRestitutionPropagation);
        }

        // Visit the complete simulation state. Writes a world, or overwrites a world with the state from an
        // image. When reading the world is either a clean shell from b2CreateWorld or a live world. Host wiring
        // (scheduler, callbacks, user data) is never touched.
        private static void b2SnapWorld(ref B2SnapStream s, B2World world)
        {
            b2SnapWorldConfig(ref s, world);

            b2SnapIdPool(ref s, world.bodyIdPool);
            b2SnapIdPool(ref s, world.shapeIdPool);
            b2SnapIdPool(ref s, world.chainIdPool);
            b2SnapIdPool(ref s, world.contactIdPool);
            b2SnapIdPool(ref s, world.jointIdPool);
            b2SnapIdPool(ref s, world.islandIdPool);
            b2SnapIdPool(ref s, world.solverSetIdPool);

            b2SnapObjectArray(ref s, ref world.solverSets, b2SnapSolverSet);

            b2SnapObjectArray(ref s, ref world.bodies, b2SnapBody);
            b2SnapObjectArray(ref s, ref world.shapes, b2SnapShape);
            b2SnapPodArray(ref s, ref world.fatAABBs);
            b2SnapObjectArray(ref s, ref world.contacts, b2SnapContact);
            b2SnapObjectArray(ref s, ref world.joints, b2SnapJoint);

            b2SnapObjectArray(ref s, ref world.chainShapes, b2SnapChain);
            b2SnapObjectArray(ref s, ref world.sensors, b2SnapSensor);
            b2SnapObjectArray(ref s, ref world.islands, b2SnapIsland);

            for (int i = 0; i < (int)B2BodyType.b2_bodyTypeCount; ++i)
            {
                b2SnapTree(ref s, world.broadPhase.trees[i]);
            }

            b2SnapHashSet(ref s, ref world.broadPhase.pairSet);

            for (int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i)
            {
                b2SnapGraphColor(ref s, ref world.constraintGraph.colors[i], i == B2_OVERFLOW_INDEX);
            }
        }

        /// <summary>
        /// Serialize the complete simulation state of world into buf. Backs the public
        /// b2World_GetSnapshot. Must be called at a step boundary (between b2World_Step calls).
        /// </summary>
        public static void b2SerializeWorld(B2World world, ref B2RecBuffer buf)
        {
            B2SnapHeader header = new B2SnapHeader();
            header.magic = B2_SNAP_MAGIC;
            header.version = B2_SNAP_VERSION;
            header.layoutHash = b2ComputeLayoutHash();
            header.flags = B2_ENABLE_VALIDATION ? B2_SNAP_FLAG_VALIDATION : 0u;
            if (b2IsDoublePrecision())
            {
                header.flags |= B2_SNAP_FLAG_DOUBLE_PRECISION;
            }

            B2SnapStream s = new B2SnapStream(buf);
            s.Raw(ref header);
            b2SnapWorld(ref s, world);
            buf = s.buffer;
        }

        // Overwrite a world with the simulation state from the stream. Returns false on a corrupt image.
        private static bool b2DeserializeIntoShell(ref B2SnapStream s, B2World world)
        {
            b2SnapWorld(ref s, world);

            // This selects one of two buffers
            if (world.endEventArrayIndex != 0 && world.endEventArrayIndex != 1)
            {
                world.endEventArrayIndex = 0;
                s.ok = false;
            }

            // Event buffers are transient and never serialized. An in-place restore reuses the live
            // world's arrays, so end events queued by a between-step mutator (b2Body_Disable and friends)
            // would survive the restore and surface after the first resimmed step. Reset to match a fresh
            // world from snapshot. The double-buffer parity is restored, but the contents must start empty.
            b2Array_Clear(ref world.bodyMoveEvents);
            b2Array_Clear(ref world.sensorBeginEvents);
            b2Array_Clear(ref world.sensorEndEvents[0]);
            b2Array_Clear(ref world.sensorEndEvents[1]);
            b2Array_Clear(ref world.contactBeginEvents);
            b2Array_Clear(ref world.contactEndEvents[0]);
            b2Array_Clear(ref world.contactEndEvents[1]);
            b2Array_Clear(ref world.contactHitEvents);
            b2Array_Clear(ref world.jointEvents);

            return s.ok;
        }

        // Validate a snapshot image header and arm the stream just past it. Returns false on a rejected
        // image (too small, bad magic, wrong version, layout mismatch), leaving the caller's world
        // untouched. A layout mismatch caused purely by differing validation builds is called out, since
        // the validation gated fields change the layout and such images can never be shared.
        private static bool b2OpenSnapshotImage(byte[] image, int offset, int size, out B2SnapStream s)
        {
            s = default;

            if (image == null || offset < 0 || size < 0 || size > image.Length - offset)
            {
                return false;
            }

            s = new B2SnapStream(image, offset, size);
            B2SnapHeader header = new B2SnapHeader();
            s.Raw(ref header);
            if (s.ok == false || header.magic != B2_SNAP_MAGIC || header.version != B2_SNAP_VERSION)
            {
                return false;
            }

            // World positions are stored at the build precision, so the layout differs irreconcilably
            // across modes. Called out before the layout hash so the cause is clear rather than a generic
            // mismatch.
            bool imageDouble = (header.flags & B2_SNAP_FLAG_DOUBLE_PRECISION) != 0;
            bool buildDouble = b2IsDoublePrecision();
            if (imageDouble != buildDouble)
            {
                b2Log($"snapshot precision mismatch: image {(imageDouble ? "double" : "float")}, this build {(buildDouble ? "double" : "float")}");
                return false;
            }

            if (header.layoutHash != b2ComputeLayoutHash())
            {
                bool imageValidation = (header.flags & B2_SNAP_FLAG_VALIDATION) != 0;
                bool buildValidation = B2_ENABLE_VALIDATION;
                if (imageValidation != buildValidation)
                {
                    b2Log($"snapshot layout mismatch: image built with validation {(imageValidation ? "on" : "off")}, this build {(buildValidation ? "on" : "off")}");
                }
                else
                {
                    b2Log("snapshot layout mismatch");
                }

                return false;
            }

            return true;
        }

        /// <summary>
        /// Create a new world from a snapshot image. Body, shape, and joint user data is empty in the new world.
        /// @param image the snapshot image
        /// @param size the size of the image in bytes
        /// @param workerCount the number of workers for the new world, independent of the source world
        /// @return the new world id, or a null id if the image is not valid for this build
        /// </summary>
        public static B2WorldId b2CreateWorldFromSnapshot(byte[] image, int size, int workerCount)
        {
            return b2CreateWorldFromSnapshot(image, 0, size, workerCount);
        }

        internal static B2WorldId b2CreateWorldFromSnapshot(byte[] image, int offset, int size, int workerCount)
        {
            if (b2OpenSnapshotImage(image, offset, size, out B2SnapStream s) == false)
            {
                return new B2WorldId();
            }

            // Build a minimal valid def so b2CreateWorld produces a fully valid shell. Capacity is only a
            // sizing hint. Every container is resized from the image below
            B2WorldDef def = b2DefaultWorldDef();
            def.workerCount = workerCount;

            B2WorldId id = b2CreateWorld(def);
            if (b2World_IsValid(id) == false)
            {
                return new B2WorldId();
            }

            if (b2DeserializeIntoShell(ref s, b2GetWorldFromId(id)) == false)
            {
                // Image was corrupt; clean up by destroying the world
                b2DestroyWorld(id);
                return new B2WorldId();
            }

            return id;
        }

        /// <summary>
        /// Restore a world in place from a snapshot image. The world id and every id that was valid when the
        /// snapshot was taken remain valid, while ids created after the snapshot become invalid. User data on
        /// bodies, shapes, and joints is lost. The world callbacks, task system, and world user data are kept.
        /// This cannot be used while recording.
        /// @return false if the image was rejected. The world is untouched unless the image is corrupt past its
        /// header, in which case the world must be destroyed.
        /// </summary>
        public static bool b2World_RestoreFromSnapshot(B2WorldId worldId, byte[] image, int size)
        {
            return b2World_RestoreFromSnapshot(worldId, image, 0, size);
        }

        internal static bool b2World_RestoreFromSnapshot(B2WorldId worldId, byte[] image, int offset, int size)
        {
            // Validate the image header before touching the world so a bad image leaves it intact
            if (b2OpenSnapshotImage(image, offset, size, out B2SnapStream s) == false)
            {
                return false;
            }

            B2World world = b2GetWorldFromId(worldId);

            // Restoring mid step would corrupt an in-flight solve
            B2_ASSERT(world.locked == false);
            if (world.locked)
            {
                return false;
            }

            if (world.recording != null)
            {
                b2Log("b2World_RestoreFromSnapshot: not supported while recording");
                return false;
            }

            // Point of no return. The slot, generation, and host wiring are kept, so held ids
            // resolve into the rebuilt world. A truncated payload past here leaves the world
            // unusable and the caller must destroy it.
            return b2DeserializeIntoShell(ref s, world);
        }

        /// <summary>
        /// Take a snapshot of the complete simulation state. This must be called between steps. User data and
        /// callbacks are not part of the snapshot.
        /// @param worldId the world to snapshot
        /// @param image the destination, or null to query the size
        /// @param capacity the number of bytes available in image
        /// @return the snapshot size in bytes. Nothing is written if this exceeds the capacity.
        /// </summary>
        public static int b2World_GetSnapshot(B2WorldId worldId, byte[] image, int capacity)
        {
            B2World world = b2GetWorldFromId(worldId);

            // Serializing mid step would capture an inconsistent, in-flight world
            B2_ASSERT(world.locked == false);
            if (world.locked)
            {
                return 0;
            }

            // Size query: count the bytes without allocating or copying the whole image
            B2RecBuffer buf = new B2RecBuffer();
            buf.countOnly = image == null;
            b2SerializeWorld(world, ref buf);

            if (image != null && buf.size <= capacity)
            {
                buf.AsSpan().CopyTo(image);
            }

            return buf.size;
        }
    }
}
