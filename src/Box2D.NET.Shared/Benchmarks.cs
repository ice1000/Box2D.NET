// SPDX-FileCopyrightText: 2022 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;
using System.Numerics;
using static Box2D.NET.B2Types;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Worlds;
using static Box2D.NET.B2Geometries;
using static Box2D.NET.B2Joints;
using static Box2D.NET.B2RevoluteJoints;
using static Box2D.NET.Shared.Humans;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2Diagnostics;
using static Box2D.NET.B2Hulls;
using static Box2D.NET.B2AABBs;
using static Box2D.NET.B2Constants;
using static Box2D.NET.B2Distances;
using static Box2D.NET.B2DynamicTrees;
using static Box2D.NET.B2Ids;

namespace Box2D.NET.Shared
{
    public static class Benchmarks
    {
#if DEBUG
        private const bool BENCHMARK_DEBUG = true;
#else
        private const bool BENCHMARK_DEBUG = false;
#endif
        private const int SPINNER_POINT_COUNT = 360;


        public static void CreateJointGrid(B2WorldId worldId)
        {
            b2World_EnableSleeping(worldId, false);

            int N = BENCHMARK_DEBUG ? 20 : 100;

            // Allocate to avoid huge stack usage
            B2BodyId[] bodies = new B2BodyId[N * N];
            int index = 0;

            B2ShapeDef shapeDef = b2DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.filter.categoryBits = 2;
            shapeDef.filter.maskBits = ~2u;

            B2Circle circle = new B2Circle(new Vector2(0.0f, 0.0f), 0.4f);

            B2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
            jointDef.@base.drawScale = 0.4f;

            B2BodyDef bodyDef = b2DefaultBodyDef();

            for (int k = 0; k < N; ++k)
            {
                for (int i = 0; i < N; ++i)
                {
                    float fk = (float)k;
                    float fi = (float)i;

                    if (k >= N / 2 - 3 && k <= N / 2 + 3 && i == 0)
                    {
                        bodyDef.type = B2BodyType.b2_staticBody;
                    }
                    else
                    {
                        bodyDef.type = B2BodyType.b2_dynamicBody;
                    }

                    bodyDef.position = new B2Pos(fk, -fi);

                    B2BodyId body = b2CreateBody(worldId, bodyDef);

                    b2CreateCircleShape(body, shapeDef, circle);

                    if (i > 0)
                    {
                        jointDef.@base.bodyIdA = bodies[index - 1];
                        jointDef.@base.bodyIdB = body;
                        jointDef.@base.localFrameA.p = new Vector2(0.0f, -0.5f);
                        jointDef.@base.localFrameB.p = new Vector2(0.0f, 0.5f);
                        b2CreateRevoluteJoint(worldId, jointDef);
                    }

                    if (k > 0)
                    {
                        jointDef.@base.bodyIdA = bodies[index - N];
                        jointDef.@base.bodyIdB = body;
                        jointDef.@base.localFrameA.p = new Vector2(0.5f, 0.0f);
                        jointDef.@base.localFrameB.p = new Vector2(-0.5f, 0.0f);
                        b2CreateRevoluteJoint(worldId, jointDef);
                    }

                    bodies[index++] = body;
                }
            }
        }

        public static void CreateLargePyramid(B2WorldId worldId)
        {
            b2World_EnableSleeping(worldId, false);

            int baseCount = BENCHMARK_DEBUG ? 20 : 100;

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.position = new B2Pos(0.0f, -1.0f);
                B2BodyId groundId = b2CreateBody(worldId, bodyDef);

                B2Polygon box = b2MakeBox(100.0f, 1.0f);
                B2ShapeDef shapeDef = b2DefaultShapeDef();
                b2CreatePolygonShape(groundId, shapeDef, box);
            }

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                //bodyDef.enableSleep = false;

                B2ShapeDef shapeDef = b2DefaultShapeDef();
                shapeDef.density = 1.0f;

                float a = 0.5f;
                B2Polygon box = b2MakeSquare(a);

                float shift = 1.0f * a;

                for (int i = 0; i < baseCount; ++i)
                {
                    float y = (2.0f * i + 1.0f) * shift;

                    for (int j = i; j < baseCount; ++j)
                    {
                        float x = (i + 1.0f) * shift + 2.0f * (j - i) * shift - a * baseCount;

                        bodyDef.position = new B2Pos(x, y);
                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                        b2CreatePolygonShape(bodyId, shapeDef, box);
                    }
                }
            }
        }

        public static void CreateSmallPyramid(B2WorldId worldId, int baseCount, float extent, float centerX, float baseY)
        {
            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.type = B2BodyType.b2_dynamicBody;

            B2ShapeDef shapeDef = b2DefaultShapeDef();

            B2Polygon box = b2MakeSquare(extent);

            for (int i = 0; i < baseCount; ++i)
            {
                float y = (2.0f * i + 1.0f) * extent + baseY;

                for (int j = i; j < baseCount; ++j)
                {
                    float x = (i + 1.0f) * extent + 2.0f * (j - i) * extent + centerX - 0.5f;
                    bodyDef.position = new B2Pos(x, y);

                    B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                    b2CreatePolygonShape(bodyId, shapeDef, box);
                }
            }
        }

        public static void CreateManyPyramids(B2WorldId worldId)
        {
            b2World_EnableSleeping(worldId, false);

            int baseCount = 10;
            float extent = 0.5f;
            int rowCount = BENCHMARK_DEBUG ? 5 : 20;
            int columnCount = BENCHMARK_DEBUG ? 5 : 20;

            B2BodyDef bodyDef = b2DefaultBodyDef();
            B2BodyId groundId = b2CreateBody(worldId, bodyDef);

            float groundDeltaY = 2.0f * extent * (baseCount + 1.0f);
            float groundWidth = 2.0f * extent * columnCount * (baseCount + 1.0f);
            B2ShapeDef shapeDef = b2DefaultShapeDef();

            float groundY = 0.0f;

            for (int i = 0; i < rowCount; ++i)
            {
                B2Segment segment = new B2Segment(new Vector2(-0.5f * groundWidth, groundY), new Vector2(0.5f * groundWidth, groundY));
                b2CreateSegmentShape(groundId, shapeDef, segment);
                groundY += groundDeltaY;
            }

            float baseWidth = 2.0f * extent * baseCount;
            float baseY = 0.0f;

            for (int i = 0; i < rowCount; ++i)
            {
                for (int j = 0; j < columnCount; ++j)
                {
                    float centerX = -0.5f * groundWidth + j * (baseWidth + 2.0f * extent) + 2.0f * extent;
                    CreateSmallPyramid(worldId, baseCount, extent, centerX, baseY);
                }

                baseY += groundDeltaY;
            }
        }

        public static B2Capacity GetManyPyramidsCapacity()
        {
            return new B2Capacity
            {
                staticShapeCount = 20,
                staticBodyCount = 1,
                dynamicShapeCount = 22000,
                dynamicBodyCount = 22000,
                contactCount = 58000,
            };
        }


        public static RainData CreateRain(B2WorldId worldId)
        {
            var rainData = new RainData();
            for (int i = 0; i < rainData.groups.Length; ++i)
            {
                rainData.groups[i] = new Group();
            }

            rainData.gridSize = 0.5f;
            rainData.gridCount = BENCHMARK_DEBUG ? 200 : 500;

            {
                B2BodyDef groundBodyDef = b2DefaultBodyDef();
                B2BodyId groundId = b2CreateBody(worldId, groundBodyDef);

                B2ShapeDef groundShapeDef = b2DefaultShapeDef();
                float y = 0.0f;
                float width = rainData.gridSize;
                float height = rainData.gridSize;

                for (int i = 0; i < (int)RainConstants.RAIN_ROW_COUNT; ++i)
                {
                    float x = -0.5f * rainData.gridCount * rainData.gridSize;
                    for (int j = 0; j <= rainData.gridCount; ++j)
                    {
                        B2Polygon box = b2MakeOffsetBox(0.5f * width, 0.5f * height, new Vector2(x, y), b2Rot_identity);
                        b2CreatePolygonShape(groundId, groundShapeDef, box);

                        //b2Segment segment = { { x - 0.5f * width, y }, { x + 0.5f * width, y } };
                        //b2CreateSegmentShape( groundId, &shapeDef, &segment );

                        x += rainData.gridSize;
                    }

                    y += 45.0f;
                }
            }

            rainData.columnCount = 0;
            rainData.columnIndex = 0;

            return rainData;
        }

        public static void CreateGroup(RainData rainData, B2WorldId worldId, int rowIndex, int columnIndex)
        {
            B2_ASSERT(rowIndex < (int)RainConstants.RAIN_ROW_COUNT && columnIndex < (int)RainConstants.RAIN_COLUMN_COUNT);

            int groupIndex = rowIndex * (int)RainConstants.RAIN_COLUMN_COUNT + columnIndex;

            float span = rainData.gridCount * rainData.gridSize;
            float groupDistance = 1.0f * span / (int)RainConstants.RAIN_COLUMN_COUNT;

            B2Pos position;
            position.X = -0.5f * span + groupDistance * (columnIndex + 0.5f);
            position.Y = 40.0f + 45.0f * rowIndex;

            float scale = 1.0f;
            float jointFriction = 0.05f;
            float jointHertz = 5.0f;
            float jointDamping = 0.5f;

            for (int i = 0; i < (int)RainConstants.RAIN_GROUP_SIZE; ++i)
            {
                ref Human human = ref rainData.groups[groupIndex].humans[i];
                CreateHuman(ref human, worldId, position, scale, jointFriction, jointHertz, jointDamping, i + 1, B2UserData.Empty, false);
                position.X += 0.5f;
            }
        }

        public static void DestroyGroup(RainData rainData, int rowIndex, int columnIndex)
        {
            B2_ASSERT(rowIndex < (int)RainConstants.RAIN_ROW_COUNT && columnIndex < (int)RainConstants.RAIN_COLUMN_COUNT);

            int groupIndex = rowIndex * (int)RainConstants.RAIN_COLUMN_COUNT + columnIndex;

            for (int i = 0; i < (int)RainConstants.RAIN_GROUP_SIZE; ++i)
            {
                DestroyHuman(ref rainData.groups[groupIndex].humans[i]);
            }
        }

        public static float StepRain(RainData rainData, B2WorldId worldId, int stepCount)
        {
            int delay = BENCHMARK_DEBUG ? 0x1F : 0x7;

            if ((stepCount & delay) == 0)
            {
                if (rainData.columnCount < (int)RainConstants.RAIN_COLUMN_COUNT)
                {
                    for (int i = 0; i < (int)RainConstants.RAIN_ROW_COUNT; ++i)
                    {
                        CreateGroup(rainData, worldId, i, rainData.columnCount);
                    }

                    rainData.columnCount += 1;
                }
                else
                {
                    for (int i = 0; i < (int)RainConstants.RAIN_ROW_COUNT; ++i)
                    {
                        DestroyGroup(rainData, i, rainData.columnIndex);
                        CreateGroup(rainData, worldId, i, rainData.columnIndex);
                    }

                    rainData.columnIndex = (rainData.columnIndex + 1) % (int)RainConstants.RAIN_COLUMN_COUNT;
                }
            }

            return 0.0f;
        }


        public static SpinnerData CreateSpinner(B2WorldId worldId)
        {
            var spinnerData = new SpinnerData();
            B2BodyId groundId;

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                groundId = b2CreateBody(worldId, bodyDef);

                Vector2[] points = new Vector2[SPINNER_POINT_COUNT];

                B2Rot q = b2MakeRot(-2.0f * B2_PI / SPINNER_POINT_COUNT);
                Vector2 p = new Vector2(40.0f, 0.0f);
                for (int i = 0; i < SPINNER_POINT_COUNT; ++i)
                {
                    points[i] = new Vector2(p.X, p.Y + 32.0f);
                    p = b2RotateVector(q, p);
                }

                B2SurfaceMaterial material = new B2SurfaceMaterial();
                material.friction = 0.1f;

                B2ChainDef chainDef = b2DefaultChainDef();
                chainDef.points = points;
                chainDef.pointCount = SPINNER_POINT_COUNT;
                chainDef.isLoop = true;
                chainDef.materials = new[] { material };
                chainDef.materialCount = 1;

                b2CreateChain(groundId, chainDef);
            }

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                bodyDef.position = new B2Pos(0.0f, 12.0f);
                bodyDef.enableSleep = false;

                B2BodyId spinnerId = b2CreateBody(worldId, bodyDef);

                B2Polygon box = b2MakeRoundedBox(0.4f, 20.0f, 0.2f);
                B2ShapeDef shapeDef = b2DefaultShapeDef();
                shapeDef.material.friction = 0.0f;
                b2CreatePolygonShape(spinnerId, shapeDef, box);

                float motorSpeed = 5.0f;
                //float maxMotorTorque = 100.0f * 40000.0f;
                float maxMotorTorque = float.MaxValue;
                B2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
                jointDef.@base.bodyIdA = groundId;
                jointDef.@base.bodyIdB = spinnerId;
                jointDef.@base.localFrameA.p = b2Body_GetLocalPoint(groundId, bodyDef.position);
                jointDef.enableMotor = true;
                jointDef.motorSpeed = motorSpeed;
                jointDef.maxMotorTorque = maxMotorTorque;

                spinnerData.spinnerId = b2CreateRevoluteJoint(worldId, jointDef);
            }

            {
                B2Capsule capsule = new B2Capsule(new Vector2(-0.25f, 0.0f), new Vector2(0.25f, 0.0f), 0.25f);
                B2Circle circle = new B2Circle(new Vector2(0.0f, 0.0f), 0.35f);
                B2Polygon square = b2MakeSquare(0.35f);

                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                B2ShapeDef shapeDef = b2DefaultShapeDef();
                shapeDef.material.friction = 0.1f;
                shapeDef.material.restitution = 0.1f;
                shapeDef.density = 0.25f;

                int bodyCount = BENCHMARK_DEBUG ? 499 : 2 * 3038;

                float x = -23.0f, y = 2.0f;
                for (int i = 0; i < bodyCount; ++i)
                {
                    bodyDef.position = new B2Pos(x, y);
                    B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                    int remainder = i % 3;
                    if (remainder == 0)
                    {
                        b2CreateCapsuleShape(bodyId, shapeDef, capsule);
                    }
                    else if (remainder == 1)
                    {
                        b2CreateCircleShape(bodyId, shapeDef, circle);
                    }
                    else if (remainder == 2)
                    {
                        b2CreatePolygonShape(bodyId, shapeDef, square);
                    }

                    x += 0.5f;

                    if (x >= 23.0f)
                    {
                        x = -23.0f;
                        y += 0.5f;
                    }
                }
            }

            return spinnerData;
        }

        public static float StepSpinner(SpinnerData spinnerData, B2WorldId worldId, int stepCount)
        {
            B2_UNUSED(worldId);
            B2_UNUSED(stepCount);

            return b2RevoluteJoint_GetCurrentAngle(spinnerData.spinnerId);
        }

        public static void CreateSmash(B2WorldId worldId, int rows, int columns, List<B2BodyId> bodyIds)
        {
            b2World_SetGravity(worldId, Vector2Zero);

            {
                B2Polygon box = b2MakeBox(4.0f, 4.0f);

                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                bodyDef.position = new B2Pos(-20.0f, 0.0f);
                bodyDef.linearVelocity = new Vector2(40.0f, 0.0f);
                B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                B2ShapeDef shapeDef = b2DefaultShapeDef();
                shapeDef.density = 8.0f;
                b2CreatePolygonShape(bodyId, shapeDef, box);
                bodyIds.Add(bodyId);
            }

            {
                float d = 0.4f;
                B2Polygon box = b2MakeSquare(0.5f * d);

                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                bodyDef.isAwake = false;

                B2ShapeDef shapeDef = b2DefaultShapeDef();

                for (int i = 0; i < columns; ++i)
                {
                    for (int j = 0; j < rows; ++j)
                    {
                        bodyDef.position.X = i * d + 30.0f;
                        bodyDef.position.Y = (j - rows / 2.0f) * d;
                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                        b2CreatePolygonShape(bodyId, shapeDef, box);
                        bodyIds.Add(bodyId);
                    }
                }
            }
        }

        public static void CreateTumbler(B2WorldId worldId)
        {
            B2BodyId groundId;
            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                groundId = b2CreateBody(worldId, bodyDef);
            }

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                bodyDef.position = new B2Pos(0.0f, 10.0f);
                B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                B2ShapeDef shapeDef = b2DefaultShapeDef();
                shapeDef.density = 50.0f;

                B2Polygon polygon;
                polygon = b2MakeOffsetBox(0.5f, 10.0f, new Vector2(10.0f, 0.0f), b2Rot_identity);
                b2CreatePolygonShape(bodyId, shapeDef, polygon);
                polygon = b2MakeOffsetBox(0.5f, 10.0f, new Vector2(-10.0f, 0.0f), b2Rot_identity);
                b2CreatePolygonShape(bodyId, shapeDef, polygon);
                polygon = b2MakeOffsetBox(10.0f, 0.5f, new Vector2(0.0f, 10.0f), b2Rot_identity);
                b2CreatePolygonShape(bodyId, shapeDef, polygon);
                polygon = b2MakeOffsetBox(10.0f, 0.5f, new Vector2(0.0f, -10.0f), b2Rot_identity);
                b2CreatePolygonShape(bodyId, shapeDef, polygon);

                float motorSpeed = 25.0f;

                B2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
                jointDef.@base.bodyIdA = groundId;
                jointDef.@base.bodyIdB = bodyId;
                jointDef.@base.localFrameA.p = new Vector2(0.0f, 10.0f);
                jointDef.@base.localFrameB.p = new Vector2(0.0f, 0.0f);
                jointDef.motorSpeed = (B2_PI / 180.0f) * motorSpeed;
                jointDef.maxMotorTorque = 1e8f;
                jointDef.enableMotor = true;

                b2CreateRevoluteJoint(worldId, jointDef);
            }

            int gridCount = BENCHMARK_DEBUG ? 20 : 45;
            {
                B2Polygon polygon = b2MakeBox(0.125f, 0.125f);
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                B2ShapeDef shapeDef = b2DefaultShapeDef();

                float y = -0.2f * gridCount + 10.0f;
                for (int i = 0; i < gridCount; ++i)
                {
                    float x = -0.2f * gridCount;

                    for (int j = 0; j < gridCount; ++j)
                    {
                        bodyDef.position = new B2Pos(x, y);
                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                        b2CreatePolygonShape(bodyId, shapeDef, polygon);

                        x += 0.4f;
                    }

                    y += 0.4f;
                }
            }
        }

        public static void CreateWasher(B2WorldId worldId)
        {
            bool kinematic = true;

            B2BodyId groundId;
            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                groundId = b2CreateBody(worldId, bodyDef);
            }

            {
                float motorSpeed = 25.0f;

                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.position = new B2Pos(0.0f, 10.0f);

                if (kinematic == true)
                {
                    bodyDef.type = B2BodyType.b2_kinematicBody;
                    bodyDef.angularVelocity = (B2_PI / 180.0f) * motorSpeed;
                    bodyDef.linearVelocity = new Vector2(0.001f, -0.002f);
                }
                else
                {
                    bodyDef.type = B2BodyType.b2_dynamicBody;
                }

                B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                B2ShapeDef shapeDef = b2DefaultShapeDef();

                float r0 = 14.0f;
                float r1 = 16.0f;
                float r2 = 18.0f;

                float angle = B2_PI / 18.0f;
                B2Rot q = new B2Rot(MathF.Cos(angle), MathF.Sin(angle));
                B2Rot qo = new B2Rot(MathF.Cos(0.1f * angle), MathF.Sin(0.1f * angle));
                Vector2 u1 = new Vector2(1.0f, 0.0f);
                for (int i = 0; i < 36; ++i)
                {
                    Vector2 u2;
                    if (i == 35)
                    {
                        u2 = new Vector2(1.0f, 0.0f);
                    }
                    else
                    {
                        u2 = b2RotateVector(q, u1);
                    }

                    {
                        Vector2 a1 = b2InvRotateVector(qo, u1);
                        Vector2 a2 = b2RotateVector(qo, u2);

                        Vector2 p1 = b2MulSV(r1, a1);
                        Vector2 p2 = b2MulSV(r2, a1);
                        Vector2 p3 = b2MulSV(r1, a2);
                        Vector2 p4 = b2MulSV(r2, a2);

                        Vector2[] points = new Vector2[] { p1, p2, p3, p4 };
                        B2Hull hull = b2ComputeHull(points, 4);

                        B2Polygon polygon = b2MakePolygon(hull, 0.0f);
                        b2CreatePolygonShape(bodyId, shapeDef, polygon);
                    }

                    if (i % 9 == 0)
                    {
                        Vector2 p1 = b2MulSV(r0, u1);
                        Vector2 p2 = b2MulSV(r1, u1);
                        Vector2 p3 = b2MulSV(r0, u2);
                        Vector2 p4 = b2MulSV(r1, u2);

                        Vector2[] points = new Vector2[] { p1, p2, p3, p4 };
                        B2Hull hull = b2ComputeHull(points, 4);

                        B2Polygon polygon = b2MakePolygon(hull, 0.0f);
                        b2CreatePolygonShape(bodyId, shapeDef, polygon);
                    }

                    u1 = u2;
                }

                if (kinematic == false)
                {
                    B2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
                    jointDef.@base.bodyIdA = groundId;
                    jointDef.@base.bodyIdB = bodyId;
                    jointDef.@base.localFrameA.p = new Vector2(0.0f, 10.0f);
                    jointDef.@base.localFrameB.p = new Vector2(0.0f, 0.0f);
                    jointDef.motorSpeed = (B2_PI / 180.0f) * motorSpeed;
                    jointDef.maxMotorTorque = 1e8f;
                    jointDef.enableMotor = true;

                    b2CreateRevoluteJoint(worldId, jointDef);
                }
            }

            {
                int gridCount = BENCHMARK_DEBUG ? 20 : 90;
                float a = 0.1f;

                B2Polygon polygon = b2MakeSquare(a);
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                B2ShapeDef shapeDef = b2DefaultShapeDef();
                shapeDef.enableHitEvents = true;

                float y = -1.1f * a * gridCount + 10.0f;
                for (int i = 0; i < gridCount; ++i)
                {
                    float x = -1.1f * a * gridCount;

                    for (int j = 0; j < gridCount; ++j)
                    {
                        bodyDef.position = new B2Pos(x, y);
                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                        b2CreatePolygonShape(bodyId, shapeDef, polygon);

                        x += 2.1f * a;
                    }

                    y += 2.1f * a;
                }
            }
        }

        public static JunkyardData CreateJunkyard(B2WorldId worldId)
        {
            var junkyardData = new JunkyardData();

            {
                float gridSize = 1.0f;

                B2BodyDef bodyDef = b2DefaultBodyDef();
                B2BodyId groundId = b2CreateBody(worldId, bodyDef);

                B2ShapeDef shapeDef = b2DefaultShapeDef();

                float y = 0.0f;
                float x = -80.0f * gridSize;
                for (int i = 0; i < 161; ++i)
                {
                    B2Polygon box = b2MakeOffsetBox(0.55f * gridSize, 0.5f * gridSize, new Vector2(x, y), b2Rot_identity);
                    b2CreatePolygonShape(groundId, shapeDef, box);
                    x += gridSize;
                }

                y = gridSize;
                x = -80.0f * gridSize;
                for (int i = 0; i < 50; ++i)
                {
                    B2Polygon box = b2MakeOffsetBox(0.5f * gridSize, 0.55f * gridSize, new Vector2(x, y), b2Rot_identity);
                    b2CreatePolygonShape(groundId, shapeDef, box);
                    y += gridSize;
                }

                y = gridSize;
                x = 80.0f * gridSize;
                for (int i = 0; i < 50; ++i)
                {
                    B2Polygon box = b2MakeOffsetBox(0.5f * gridSize, 0.55f * gridSize, new Vector2(x, y), b2Rot_identity);
                    b2CreatePolygonShape(groundId, shapeDef, box);
                    y += gridSize;
                }
            }

            int columnCount = 200;
            int rowCount = BENCHMARK_DEBUG ? 2 : 40;

            float radius = 0.25f;
            B2Polygon polygon;
            {
                // Fibonacci sphere algorithm
                float phi = B2_PI * (MathF.Sqrt(5.0f) - 1.0f);
                Vector2[] points = new Vector2[5];

                for (int i = 0; i < 5; ++i)
                {
                    float theta = phi * i;
                    B2CosSin cs = b2ComputeCosSin(theta);
                    points[i].X = radius * cs.cosine;
                    points[i].Y = radius * cs.sine;
                }

                B2Hull hull = b2ComputeHull(points, 5);
                polygon = b2MakePolygon(hull, 0.0f);
            }

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.type = B2BodyType.b2_dynamicBody;
                B2ShapeDef shapeDef = b2DefaultShapeDef();

                float side = -0.1f;
                float yStart = 15.0f;

                for (int i = 0; i < columnCount; ++i)
                {
                    float x = 1.5f * (2.0f * i - columnCount) * radius;

                    for (int j = 0; j < rowCount; ++j)
                    {
                        float y = 4.0f * j * radius + yStart;

                        bodyDef.position = new B2Pos(x + side, y);
                        side = -side;

                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                        b2CreatePolygonShape(bodyId, shapeDef, polygon);
                    }
                }

                bodyDef.type = B2BodyType.b2_kinematicBody;
                bodyDef.position = b2Pos_zero;
                junkyardData.pusherId = b2CreateBody(worldId, bodyDef);
                B2Polygon pusherBox = b2MakeOffsetBox(2.0f, 4.0f, new Vector2(0.0f, 4.0f), b2Rot_identity);
                b2CreatePolygonShape(junkyardData.pusherId, shapeDef, pusherBox);
            }

            return junkyardData;
        }

        public static float StepJunkyard(JunkyardData junkyardData, B2WorldId worldId, int stepCount)
        {
            B2_UNUSED(worldId);

            float timeStep = 1.0f / 60.0f;
            float time = timeStep * stepCount;
            B2CosSin cs = b2ComputeCosSin(0.2f * time);
            B2WorldTransform target = new B2WorldTransform(new B2Pos(60.0f * cs.sine, 0.0f), b2Rot_identity);
            b2Body_SetTargetTransform(junkyardData.pusherId, target, timeStep, true);
            return 0.0f;
        }

        private const int BUOYANCY_COLUMN_COUNT = 200;
        private const int BUOYANCY_ROW_COUNT = BENCHMARK_DEBUG ? 2 : 40;

        public const float BUOYANCY_HALF_WIDTH = 100.0f;
        private const float BUOYANCY_WATER_LEVEL = 25.0f;

        // Same tuning as the Buoyancy sample
        private const float BUOYANCY_WATER_DENSITY = 2.0f;
        private const float BUOYANCY_LINEAR_DRAG = 4.0f;
        private const float BUOYANCY_ANGULAR_DRAG = 4.0f;

        private static float BuoyancyRandom(ref uint state, float lower, float upper)
        {
            state = 1664525u * state + 1013904223u;
            float unit = (float)(state >> 8) * (1.0f / 16777216.0f);
            return lower + (upper - lower) * unit;
        }

        private static B2Plane MakeBuoyancyWaterPlane(int stepCount)
        {
            // Slow sloshing keeps the floaters moving so the clip cases vary
            float time = stepCount / 60.0f;
            B2CosSin wave = b2ComputeCosSin(0.5f * time);
            B2CosSin tilt = b2ComputeCosSin(0.04f * wave.sine);
            Vector2 normal = new Vector2(-tilt.sine, tilt.cosine);
            return new B2Plane(normal, normal.Y * BUOYANCY_WATER_LEVEL);
        }

        public static B2Capacity GetBuoyancyCapacity()
        {
            return new B2Capacity
            {
                staticShapeCount = 3,
                dynamicShapeCount = BENCHMARK_DEBUG ? 400 : 8000,
                staticBodyCount = 1,
                dynamicBodyCount = BENCHMARK_DEBUG ? 400 : 8000,
                contactCount = BENCHMARK_DEBUG ? 1500 : 32000,
                arenaByteCount = (BENCHMARK_DEBUG ? 170 : 3700) * 1024,
            };
        }

        // A wide tank of mixed shapes and densities in water. Floaters and sinkers both pile up, and every
        // shape gets buoyancy every step.
        public static BuoyancyData CreateBuoyancy(B2WorldId worldId)
        {
            b2World_EnableSleeping(worldId, false);

            BuoyancyData data = new BuoyancyData();
            data.waterPlane = MakeBuoyancyWaterPlane(0);

            float halfWidth = BUOYANCY_HALF_WIDTH;
            float height = 100.0f;

            {
                B2BodyDef groundDef = b2DefaultBodyDef();
                B2BodyId groundId = b2CreateBody(worldId, groundDef);

                B2ShapeDef groundShapeDef = b2DefaultShapeDef();
                B2Segment floor = new B2Segment(new Vector2(-halfWidth, 0.0f), new Vector2(halfWidth, 0.0f));
                b2CreateSegmentShape(groundId, groundShapeDef, floor);

                B2Segment leftWall = new B2Segment(new Vector2(-halfWidth, 0.0f), new Vector2(-halfWidth, height));
                b2CreateSegmentShape(groundId, groundShapeDef, leftWall);

                B2Segment rightWall = new B2Segment(new Vector2(halfWidth, 0.0f), new Vector2(halfWidth, height));
                b2CreateSegmentShape(groundId, groundShapeDef, rightWall);
            }

            uint state = 12345u;

            // Relative to the water density, so some float high, some float low, and some sink
            float[] densities = { 0.5f, 1.0f, 1.5f, 3.0f };

            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.type = B2BodyType.b2_dynamicBody;
            B2ShapeDef shapeDef = b2DefaultShapeDef();

            float spacing = 0.98f * halfWidth / BUOYANCY_COLUMN_COUNT * 2.0f;
            float yStart = 32.0f;

            Span<Vector2> points = stackalloc Vector2[6];

            for (int i = 0; i < BUOYANCY_COLUMN_COUNT; ++i)
            {
                float x = -halfWidth + (i + 0.5f) * spacing + 0.01f * halfWidth;

                for (int j = 0; j < BUOYANCY_ROW_COUNT; ++j)
                {
                    bodyDef.position = new B2Pos(x, yStart + j * spacing);
                    bodyDef.rotation = b2MakeRot(BuoyancyRandom(ref state, -B2_PI, B2_PI));
                    B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                    shapeDef.density = densities[(int)BuoyancyRandom(ref state, 0.0f, 3.999f)];

                    float scale = BuoyancyRandom(ref state, 0.15f, 0.3f);
                    int type = (int)BuoyancyRandom(ref state, 0.0f, 4.999f);

                    B2ShapeId shapeId;
                    if (type == 0)
                    {
                        B2Circle circle = new B2Circle(new Vector2(0.0f, 0.0f), scale);
                        shapeId = b2CreateCircleShape(bodyId, shapeDef, circle);
                    }
                    else if (type == 1)
                    {
                        B2Capsule capsule = new B2Capsule(new Vector2(-scale, 0.0f), new Vector2(scale, 0.0f), 0.5f * scale);
                        shapeId = b2CreateCapsuleShape(bodyId, shapeDef, capsule);
                    }
                    else if (type == 2)
                    {
                        B2Polygon box = b2MakeBox(1.5f * scale, 0.5f * scale);
                        shapeId = b2CreatePolygonShape(bodyId, shapeDef, box);
                    }
                    else if (type == 3)
                    {
                        B2Polygon box = b2MakeRoundedBox(scale, 0.5f * scale, 0.25f * scale);
                        shapeId = b2CreatePolygonShape(bodyId, shapeDef, box);
                    }
                    else
                    {
                        for (int k = 0; k < 6; ++k)
                        {
                            B2CosSin cs = b2ComputeCosSin(k * (B2_PI / 3.0f));
                            float r = scale * BuoyancyRandom(ref state, 0.8f, 1.2f);
                            points[k] = new Vector2(r * cs.cosine, r * cs.sine);
                        }

                        B2Hull hull = b2ComputeHull(points, 6);
                        B2Polygon polygon = b2MakePolygon(hull, 0.0f);
                        shapeId = b2CreatePolygonShape(bodyId, shapeDef, polygon);
                    }

                    data.shapeIds.Add(shapeId);
                }
            }

            return data;
        }

        public static float StepBuoyancy(BuoyancyData data, B2WorldId worldId, int stepCount)
        {
            B2_UNUSED(worldId);

            B2Plane plane = MakeBuoyancyWaterPlane(stepCount);
            data.waterPlane = plane;
            B2Pos waterPosition = new B2Pos(0.0f, BUOYANCY_WATER_LEVEL);

            for (int i = 0; i < data.shapeIds.Count; ++i)
            {
                b2Shape_ApplyBuoyancy(data.shapeIds[i], plane.normal, waterPosition, BUOYANCY_WATER_DENSITY, Vector2.Zero,
                    BUOYANCY_LINEAR_DRAG, BUOYANCY_ANGULAR_DRAG, true);
            }

            return 0.0f;
        }

        // Lifted from samples/sample_benchmark.cpp BenchmarkBarrel (e_compoundShape branch).
        // Each dynamic body is a compound of two triangular polygon shapes.
        public static void CreateCompounds(B2WorldId worldId)
        {
            {
                float gridSize = 1.0f;

                B2BodyDef groundBodyDef = b2DefaultBodyDef();
                B2BodyId groundId = b2CreateBody(worldId, groundBodyDef);

                B2ShapeDef groundShapeDef = b2DefaultShapeDef();

                float y = 0.0f;
                float x = -40.0f * gridSize;
                for (int i = 0; i < 81; ++i)
                {
                    B2Polygon box = b2MakeOffsetBox(0.55f * gridSize, 0.5f * gridSize, new Vector2(x, y), b2Rot_identity);
                    b2CreatePolygonShape(groundId, groundShapeDef, box);
                    x += gridSize;
                }

                y = gridSize;
                x = -40.0f * gridSize;
                for (int i = 0; i < 100; ++i)
                {
                    B2Polygon box = b2MakeOffsetBox(0.5f * gridSize, 0.55f * gridSize, new Vector2(x, y), b2Rot_identity);
                    b2CreatePolygonShape(groundId, groundShapeDef, box);
                    y += gridSize;
                }

                y = gridSize;
                x = 40.0f * gridSize;
                for (int i = 0; i < 100; ++i)
                {
                    B2Polygon box = b2MakeOffsetBox(0.5f * gridSize, 0.55f * gridSize, new Vector2(x, y), b2Rot_identity);
                    b2CreatePolygonShape(groundId, groundShapeDef, box);
                    y += gridSize;
                }

                B2Segment segment = new B2Segment(new Vector2(-800.0f, -80.0f), new Vector2(800.0f, -80.0f));
                b2CreateSegmentShape(groundId, groundShapeDef, segment);
            }

            int columnCount = BENCHMARK_DEBUG ? 10 : 20;
            int rowCount = BENCHMARK_DEBUG ? 40 : 150;

            Vector2[] leftPoints = new Vector2[] { new Vector2(-1.0f, 0.0f), new Vector2(0.5f, 1.0f), new Vector2(0.0f, 2.0f) };
            B2Hull leftHull = b2ComputeHull(leftPoints, 3);
            B2Polygon left = b2MakePolygon(leftHull, 0.0f);

            Vector2[] rightPoints = new Vector2[] { new Vector2(1.0f, 0.0f), new Vector2(-0.5f, 1.0f), new Vector2(0.0f, 2.0f) };
            B2Hull rightHull = b2ComputeHull(rightPoints, 3);
            B2Polygon right = b2MakePolygon(rightHull, 0.0f);

            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.type = B2BodyType.b2_dynamicBody;

            B2ShapeDef shapeDef = b2DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.material.friction = 0.5f;

            // Match the sample exactly: centery is computed before shift is reset for the compound branch.
            float shift = 2.0f;
            float extray = 0.25f;
            float side = 0.25f;
            float centerx = shift * columnCount / 2.0f - 1.0f;
            float centery = 1.15f / 2.0f;
            float yStart = 5.0f;

            for (int i = 0; i < columnCount; ++i)
            {
                float x = i * shift - centerx;

                for (int j = 0; j < rowCount; ++j)
                {
                    float y = j * (shift + extray) + centery + yStart;

                    bodyDef.position = new B2Pos(x + side, y);
                    side = -side;

                    B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                    b2CreatePolygonShape(bodyId, shapeDef, left);
                    b2CreatePolygonShape(bodyId, shapeDef, right);
                }
            }
        }

        private const int SLEEP_PYRAMID_COUNT = 10;

        // Reports two bodies that are certain to share a touching contact, so the filter joint below always
        // lands inside one island.
        private static void CreateSleepPyramid(B2WorldId worldId, int baseCount, float extent, float centerX, out B2BodyId bodyIdA,
            out B2BodyId bodyIdB)
        {
            bodyIdA = b2_nullBodyId;
            bodyIdB = b2_nullBodyId;

            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.type = B2BodyType.b2_dynamicBody;
            bodyDef.sleepThreshold = 1.0f;

            B2ShapeDef shapeDef = b2DefaultShapeDef();
            B2Polygon box = b2MakeSquare(extent);

            for (int i = 0; i < baseCount; ++i)
            {
                float y = (2.0f * i + 1.0f) * extent;

                for (int j = i; j < baseCount; ++j)
                {
                    float x = (i + 1.0f) * extent + 2.0f * (j - i) * extent + centerX;
                    bodyDef.position = new B2Pos(x, y);

                    B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                    b2CreatePolygonShape(bodyId, shapeDef, box);

                    if (i == 0 && j == 0)
                    {
                        bodyIdA = bodyId;
                    }
                    else if (i == 1 && j == 1)
                    {
                        // Rests on the base body above, so the pair always has a touching contact
                        bodyIdB = bodyId;
                    }
                }
            }
        }

        public static B2Capacity GetSleepCapacity()
        {
            return new B2Capacity
            {
                staticShapeCount = 1,
                dynamicShapeCount = BENCHMARK_DEBUG ? 400 : 21000,
                staticBodyCount = 1,
                dynamicBodyCount = BENCHMARK_DEBUG ? 400 : 21000,
                contactCount = BENCHMARK_DEBUG ? 1200 : 68000,
                arenaByteCount = (BENCHMARK_DEBUG ? 190 : 10000) * 1024,
            };
        }

        // Stress tests waking and sleeping.
        public static SleepData CreateSleep(B2WorldId worldId)
        {
            SleepData data = new SleepData();
            data.bodyIdA = new B2BodyId[SLEEP_PYRAMID_COUNT];
            data.bodyIdB = new B2BodyId[SLEEP_PYRAMID_COUNT];

            int baseCount = BENCHMARK_DEBUG ? 8 : 60;
            float extent = 0.5f;

            float baseWidth = 2.0f * extent * baseCount;
            float pitch = baseWidth + 8.0f * extent;
            float span = pitch * (SLEEP_PYRAMID_COUNT - 1);

            {
                B2BodyDef bodyDef = b2DefaultBodyDef();
                bodyDef.position = new B2Pos(0.0f, -1.0f);
                B2BodyId groundId = b2CreateBody(worldId, bodyDef);

                B2Polygon box = b2MakeBox(0.5f * span + baseWidth, 1.0f);
                B2ShapeDef shapeDef = b2DefaultShapeDef();
                b2CreatePolygonShape(groundId, shapeDef, box);
            }

            for (int i = 0; i < SLEEP_PYRAMID_COUNT; ++i)
            {
                float centerX = -0.5f * span + i * pitch - 0.5f * baseWidth;
                CreateSleepPyramid(worldId, baseCount, extent, centerX, out data.bodyIdA[i], out data.bodyIdB[i]);
            }

            return data;
        }

        public static float StepSleep(SleepData data, B2WorldId worldId, int stepCount)
        {
            B2_UNUSED(stepCount);

            for (int i = 0; i < SLEEP_PYRAMID_COUNT; ++i)
            {
                if (b2Body_IsAwake(data.bodyIdA[i]) == false)
                {
                    // Creating and destroying a joint engages the island splitter
                    B2FilterJointDef jointDef = b2DefaultFilterJointDef();
                    jointDef.@base.bodyIdA = data.bodyIdA[i];
                    jointDef.@base.bodyIdB = data.bodyIdB[i];
                    B2JointId jointId = b2CreateFilterJoint(worldId, jointDef);

                    // This wakes the island
                    b2DestroyJoint(jointId);

                    // Only one per step
                    break;
                }
            }

            return 0.0f;
        }

        // Query benchmark. A sparse grid of static boxes like the cast sample, a pile of dynamic boxes
        // settling on a ground inside it with a kinematic paddle keeping some of them awake, and a few
        // static sensors in the pile. Every step runs a fixed set of closest rays, circle casts and box
        // overlaps, once with the default filter and once with a mask that hits one category in three.
        // The queries are precomputed so only the tree work lands in the step time.
        private const int QUERY_COUNT = BENCHMARK_DEBUG ? 100 : 1000;

        // A class because the world queries take the context as an object. One instance is reused for all
        // the queries of a step so they do not allocate.
        private sealed class QueryContext
        {
            public float fraction;
            public int overlapCount;
        }

        // Repeatable is all this needs to be
        private static float QueryRandom(ref uint state, float lower, float upper)
        {
            state = 1664525u * state + 1013904223u;
            float unit = (float)(state >> 8) * (1.0f / 16777216.0f);
            return lower + (upper - lower) * unit;
        }

        public static B2Capacity GetQueriesCapacity()
        {
            return new B2Capacity
            {
                staticShapeCount = BENCHMARK_DEBUG ? 670 : 28000,
                dynamicShapeCount = BENCHMARK_DEBUG ? 550 : 2200,
                staticBodyCount = BENCHMARK_DEBUG ? 670 : 28000,
                dynamicBodyCount = BENCHMARK_DEBUG ? 560 : 2300,
                contactCount = BENCHMARK_DEBUG ? 2400 : 9800,
                arenaByteCount = (BENCHMARK_DEBUG ? 270 : 930) * 1024,
            };
        }

        public static QueryBenchmarkData CreateQueries(B2WorldId worldId)
        {
            QueryBenchmarkData data = new QueryBenchmarkData();
            uint state = 1234;

            float extent = BENCHMARK_DEBUG ? 100.0f : 500.0f;
            int cellCount = BENCHMARK_DEBUG ? 100 : 500;
            float fill = 0.1f;

            // The pile keeps this region of the grid clear
            float pileX = 0.4f * extent;
            float pileY = 0.3f * extent;
            B2AABB clear = new B2AABB(new Vector2(pileX - 10.0f, pileY - 10.0f), new Vector2(pileX + 50.0f, pileY + 60.0f));

            B2BodyDef bodyDef = b2DefaultBodyDef();
            B2ShapeDef shapeDef = b2DefaultShapeDef();

            for (int i = 0; i < cellCount; ++i)
            {
                float y = (float)i;
                for (int j = 0; j < cellCount; ++j)
                {
                    float x = (float)j;

                    float fillTest = QueryRandom(ref state, 0.0f, 1.0f);
                    float ratio = QueryRandom(ref state, 1.0f, 5.0f);
                    float halfWidth = QueryRandom(ref state, 0.05f, 0.25f);
                    float orientation = QueryRandom(ref state, 0.0f, 1.0f);
                    int category = (int)QueryRandom(ref state, 0.0f, 2.999f);

                    if (fillTest > fill)
                    {
                        continue;
                    }

                    if (clear.lowerBound.X <= x && x <= clear.upperBound.X && clear.lowerBound.Y <= y && y <= clear.upperBound.Y)
                    {
                        continue;
                    }

                    bodyDef.position = new B2Pos(x, y);
                    B2BodyId bodyId = b2CreateBody(worldId, bodyDef);

                    B2Polygon box = orientation > 0.5f ? b2MakeBox(ratio * halfWidth, halfWidth) : b2MakeBox(halfWidth, ratio * halfWidth);
                    shapeDef.filter.categoryBits = 1ul << category;
                    b2CreatePolygonShape(bodyId, shapeDef, box);
                }
            }

            shapeDef.filter.categoryBits = 1;

            // Ground for the pile
            {
                bodyDef.position = new B2Pos(0.0f, 0.0f);
                B2BodyId groundId = b2CreateBody(worldId, bodyDef);
                B2Segment segment = new B2Segment(new Vector2(pileX - 10.0f, pileY), new Vector2(pileX + 50.0f, pileY));
                b2CreateSegmentShape(groundId, shapeDef, segment);
            }

            // Static sensors sitting in the pile
            {
                B2ShapeDef sensorDef = b2DefaultShapeDef();
                sensorDef.isSensor = true;
                B2Polygon sensorBox = b2MakeSquare(2.0f);
                for (int i = 0; i < 8; ++i)
                {
                    bodyDef.position = new B2Pos(pileX + 4.0f * i, pileY + 2.0f);
                    B2BodyId sensorId = b2CreateBody(worldId, bodyDef);
                    b2CreatePolygonShape(sensorId, sensorDef, sensorBox);
                }
            }

            // The pile, dropped from just above the ground so it settles quickly
            {
                int columnCount = BENCHMARK_DEBUG ? 20 : 40;
                int rowCount = BENCHMARK_DEBUG ? 25 : 50;
                float spacing = 0.55f;
                B2Polygon box = b2MakeSquare(0.25f);

                bodyDef.type = B2BodyType.b2_dynamicBody;
                for (int i = 0; i < rowCount; ++i)
                {
                    for (int j = 0; j < columnCount; ++j)
                    {
                        bodyDef.position = new B2Pos(pileX + spacing * j, pileY + 1.0f + spacing * i);
                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                        b2CreatePolygonShape(bodyId, shapeDef, box);
                    }
                }
            }

            // Kinematic paddle sweeping through the bottom of the pile
            {
                bodyDef.type = B2BodyType.b2_kinematicBody;
                bodyDef.position = new B2Pos(pileX - 5.0f, pileY + 1.2f);
                bodyDef.linearVelocity = new Vector2(5.0f, 0.0f);
                data.paddleId = b2CreateBody(worldId, bodyDef);
                B2Polygon paddle = b2MakeBox(1.0f, 1.0f);
                b2CreatePolygonShape(data.paddleId, shapeDef, paddle);
                data.paddleMinX = pileX - 5.0f;
                data.paddleMaxX = pileX + 30.0f;
            }

            // Rays and casts cross the whole world, overlaps are centered on the origins
            data.origins = new B2Pos[QUERY_COUNT];
            data.translations = new Vector2[QUERY_COUNT];
            for (int i = 0; i < QUERY_COUNT; ++i)
            {
                float x1 = QueryRandom(ref state, 0.0f, extent);
                float y1 = QueryRandom(ref state, 0.0f, extent);
                float x2 = QueryRandom(ref state, 0.0f, extent);
                float y2 = QueryRandom(ref state, 0.0f, extent);
                data.origins[i] = new B2Pos(x1, y1);
                data.translations[i] = new Vector2(x2 - x1, y2 - y1);
            }

            return data;
        }

        private static float QueryCastClosest(B2ShapeId shapeId, B2Pos point, Vector2 normal, float fraction, ref QueryContext context)
        {
            context.fraction = fraction;
            return fraction;
        }

        private static bool QueryOverlapCount(B2ShapeId shapeId, object context)
        {
            ((QueryContext)context).overlapCount += 1;
            return true;
        }

        public static float StepQueries(QueryBenchmarkData data, B2WorldId worldId, int stepCount)
        {
            B2_UNUSED(stepCount);

            // Reverse the paddle at the ends of its sweep
            B2Pos paddlePosition = b2Body_GetPosition(data.paddleId);
            if (paddlePosition.X > data.paddleMaxX)
            {
                b2Body_SetLinearVelocity(data.paddleId, new Vector2(-5.0f, 0.0f));
            }
            else if (paddlePosition.X < data.paddleMinX)
            {
                b2Body_SetLinearVelocity(data.paddleId, new Vector2(5.0f, 0.0f));
            }

            B2ShapeProxy circle = b2MakeProxy(Vector2.Zero, 1, 0.1f);
            B2AABB aabb = new B2AABB(new Vector2(-5.0f, -5.0f), new Vector2(5.0f, 5.0f));
            QueryContext context = new QueryContext();

            int hitCount = 0;
            B2TreeStats stats = new B2TreeStats();

            for (int f = 0; f < 2; ++f)
            {
                B2QueryFilter filter = b2DefaultQueryFilter();
                if (f == 1)
                {
                    filter.maskBits = 1;
                }

                for (int i = 0; i < QUERY_COUNT; ++i)
                {
                    B2RayResult result = b2World_CastRayClosest(worldId, data.origins[i], data.translations[i], filter);
                    stats.nodeVisits += result.nodeVisits;
                    stats.leafVisits += result.leafVisits;
                    hitCount += result.hit ? 1 : 0;
                }

                for (int i = 0; i < QUERY_COUNT; ++i)
                {
                    context.fraction = 1.0f;
                    B2TreeStats castStats = b2World_CastShape(worldId, data.origins[i], ref circle, data.translations[i], filter,
                        QueryCastClosest, context);
                    stats.nodeVisits += castStats.nodeVisits;
                    stats.leafVisits += castStats.leafVisits;
                    hitCount += context.fraction < 1.0f ? 1 : 0;
                }

                for (int i = 0; i < QUERY_COUNT; ++i)
                {
                    context.overlapCount = 0;
                    B2TreeStats overlapStats = b2World_OverlapAABB(worldId, data.origins[i], aabb, filter, QueryOverlapCount, context);
                    stats.nodeVisits += overlapStats.nodeVisits;
                    stats.leafVisits += overlapStats.leafVisits;
                    hitCount += context.overlapCount;
                }
            }

            data.stats.nodeVisits += stats.nodeVisits;
            data.stats.leafVisits += stats.leafVisits;

            return (float)hitCount;
        }

        // Tree cast benchmark. The queries grid goes into a bare dynamic tree one proxy at a time and is
        // never rebuilt, which is the tree a game runs on. Every step casts the same rays through
        // the tree at full extent, at 25 units and at 5 units, with the default mask and with
        // a mask that hits one category in three, then the same directions as box casts. The callback
        // clips to the tight box, so hits and fraction sums match across builds and nothing but the tree
        // is in the step time. Full extent rays shrink the fraction as they go, 25 unit rays sit at the
        // cache edge of this tree, 5 unit rays are the game case.
        private const int TREE_CAST_RAY_COUNT = BENCHMARK_DEBUG ? 100 : 1000;
        private const int TREE_CAST_LENGTH_COUNT = 3;

        // Static proxies get the speculative distance twice, once in the shape box and once as the margin
        private static float TREE_CAST_MARGIN => 2.0f * B2_SPECULATIVE_DISTANCE;

        // The queries benchmark casts a circle of this radius, the tree sees its box
        private const float TREE_CAST_BOX_EXTENT = 0.1f;

        private struct TreeCastContext
        {
            public B2AABB[] tightBoxes;
            public float fraction;
        }

        // Entry fraction of a ray into a box, negative for a miss. An origin inside or on the box is a miss,
        // which matches the polygon cast the world runs, and zero would end the traversal.
        private static float TreeCastRayBox(in B2AABB box, Vector2 p, Vector2 d, float maxFraction)
        {
            float tmin = 0.0f;
            float tmax = maxFraction;

            if (d.X == 0.0f)
            {
                if (p.X < box.lowerBound.X || box.upperBound.X < p.X)
                {
                    return -1.0f;
                }
            }
            else
            {
                float inv = 1.0f / d.X;
                float t1 = (box.lowerBound.X - p.X) * inv;
                float t2 = (box.upperBound.X - p.X) * inv;
                if (t1 > t2)
                {
                    (t1, t2) = (t2, t1);
                }

                tmin = b2MaxFloat(tmin, t1);
                tmax = b2MinFloat(tmax, t2);
                if (tmin > tmax)
                {
                    return -1.0f;
                }
            }

            if (d.Y == 0.0f)
            {
                if (p.Y < box.lowerBound.Y || box.upperBound.Y < p.Y)
                {
                    return -1.0f;
                }
            }
            else
            {
                float inv = 1.0f / d.Y;
                float t1 = (box.lowerBound.Y - p.Y) * inv;
                float t2 = (box.upperBound.Y - p.Y) * inv;
                if (t1 > t2)
                {
                    (t1, t2) = (t2, t1);
                }

                tmin = b2MaxFloat(tmin, t1);
                tmax = b2MinFloat(tmax, t2);
                if (tmin > tmax)
                {
                    return -1.0f;
                }
            }

            if (tmin <= 0.0f)
            {
                return -1.0f;
            }

            return tmin;
        }

        private static float TreeCastRayCallback(in B2RayCastInput input, int proxyId, ulong userData, ref TreeCastContext context)
        {
            float fraction = TreeCastRayBox(context.tightBoxes[userData], input.origin, input.translation, input.maxFraction);
            if (fraction < 0.0f)
            {
                return -1.0f;
            }

            context.fraction = fraction;
            return fraction;
        }

        // A box sweep against a box is a ray from the cast box center against the target grown by the extents
        private static float TreeCastBoxCallback(in B2BoxCastInput input, int proxyId, ulong userData, ref TreeCastContext context)
        {
            B2AABB tight = context.tightBoxes[userData];
            Vector2 extents = b2AABB_Extents(input.box);
            B2AABB grown = new B2AABB(b2Sub(tight.lowerBound, extents), b2Add(tight.upperBound, extents));
            float fraction = TreeCastRayBox(grown, b2AABB_Center(input.box), input.translation, input.maxFraction);
            if (fraction < 0.0f)
            {
                return -1.0f;
            }

            context.fraction = fraction;
            return fraction;
        }

        private static void TreeCastAddBox(TreeCastData data, Vector2 center, float hx, float hy, ulong categoryBits)
        {
            B2AABB tight = new B2AABB(new Vector2(center.X - hx, center.Y - hy), new Vector2(center.X + hx, center.Y + hy));
            B2AABB fat = new B2AABB(
                new Vector2(tight.lowerBound.X - TREE_CAST_MARGIN, tight.lowerBound.Y - TREE_CAST_MARGIN),
                new Vector2(tight.upperBound.X + TREE_CAST_MARGIN, tight.upperBound.Y + TREE_CAST_MARGIN));

            int index = data.proxyCount;
            data.tightBoxes[index] = tight;
            data.proxyCount += 1;
            b2CreateTreeProxy(data.tree, fat, categoryBits, (ulong)index);
        }

        // The world stays empty, the tree belongs to the returned data
        public static TreeCastData CreateTreeCast(B2WorldId worldId)
        {
            B2_UNUSED(worldId);

            TreeCastData data = new TreeCastData();

            // Same generator and seed as the queries benchmark so the grid matches it
            uint state = 1234;

            float extent = BENCHMARK_DEBUG ? 100.0f : 500.0f;
            int cellCount = BENCHMARK_DEBUG ? 100 : 500;
            float fill = 0.1f;

            // The pile keeps this region of the grid clear
            float pileX = 0.4f * extent;
            float pileY = 0.3f * extent;
            B2AABB clear = new B2AABB(new Vector2(pileX - 10.0f, pileY - 10.0f), new Vector2(pileX + 50.0f, pileY + 60.0f));

            // A tenth of the cells fill, the ground and the sensors come after
            int proxyCapacity = cellCount * cellCount / 5;
            data.tightBoxes = new B2AABB[proxyCapacity];
            data.tree = b2CreateDynamicTree(proxyCapacity);

            for (int i = 0; i < cellCount; ++i)
            {
                float y = (float)i;
                for (int j = 0; j < cellCount; ++j)
                {
                    float x = (float)j;

                    float fillTest = QueryRandom(ref state, 0.0f, 1.0f);
                    float ratio = QueryRandom(ref state, 1.0f, 5.0f);
                    float halfWidth = QueryRandom(ref state, 0.05f, 0.25f);
                    float orientation = QueryRandom(ref state, 0.0f, 1.0f);
                    int category = (int)QueryRandom(ref state, 0.0f, 2.999f);

                    if (fillTest > fill)
                    {
                        continue;
                    }

                    if (clear.lowerBound.X <= x && x <= clear.upperBound.X && clear.lowerBound.Y <= y && y <= clear.upperBound.Y)
                    {
                        continue;
                    }

                    float hx = orientation > 0.5f ? ratio * halfWidth : halfWidth;
                    float hy = orientation > 0.5f ? halfWidth : ratio * halfWidth;
                    TreeCastAddBox(data, new Vector2(x, y), hx, hy, 1ul << category);
                }
            }

            // Ground for the pile, a degenerate box
            TreeCastAddBox(data, new Vector2(pileX + 20.0f, pileY), 30.0f, 0.0f, 1);

            // Static sensors sitting in the pile
            for (int i = 0; i < 8; ++i)
            {
                TreeCastAddBox(data, new Vector2(pileX + 4.0f * i, pileY + 2.0f), 2.0f, 2.0f, 1);
            }

            // Rays cross the whole world, then the same directions cut to the shorter lengths
            float[] lengths = { 0.0f, 25.0f, 5.0f };
            data.origins = new Vector2[TREE_CAST_RAY_COUNT];
            data.translations = new Vector2[TREE_CAST_LENGTH_COUNT][];
            for (int k = 0; k < TREE_CAST_LENGTH_COUNT; ++k)
            {
                data.translations[k] = new Vector2[TREE_CAST_RAY_COUNT];
            }

            for (int i = 0; i < TREE_CAST_RAY_COUNT; ++i)
            {
                float x1 = QueryRandom(ref state, 0.0f, extent);
                float y1 = QueryRandom(ref state, 0.0f, extent);
                float x2 = QueryRandom(ref state, 0.0f, extent);
                float y2 = QueryRandom(ref state, 0.0f, extent);
                Vector2 t = new Vector2(x2 - x1, y2 - y1);
                data.origins[i] = new Vector2(x1, y1);
                data.translations[0][i] = t;

                float length = b2Length(t);
                for (int k = 1; k < TREE_CAST_LENGTH_COUNT; ++k)
                {
                    float scale = length > 0.0f ? lengths[k] / length : 0.0f;
                    data.translations[k][i] = b2MulSV(scale, t);
                }
            }

            return data;
        }

        public static float StepTreeCast(TreeCastData data, B2WorldId worldId, int stepCount)
        {
            B2_UNUSED(worldId, stepCount);

            B2DynamicTree tree = data.tree;
            B2TreeStats stats = new B2TreeStats();
            int hitCount = 0;

            TreeCastContext context = new TreeCastContext();
            context.tightBoxes = data.tightBoxes;

            for (int k = 0; k < TREE_CAST_LENGTH_COUNT; ++k)
            {
                Vector2[] translations = data.translations[k];

                for (int m = 0; m < 2; ++m)
                {
                    ulong maskBits = m == 0 ? B2_DEFAULT_MASK_BITS : 1;

                    for (int i = 0; i < TREE_CAST_RAY_COUNT; ++i)
                    {
                        B2RayCastInput input = new B2RayCastInput(data.origins[i], translations[i], 1.0f);
                        context.fraction = 1.0f;
                        B2TreeStats castStats = b2DynamicTree_CastRay(tree, input, maskBits, TreeCastRayCallback, ref context);
                        stats.nodeVisits += castStats.nodeVisits;
                        stats.leafVisits += castStats.leafVisits;
                        hitCount += context.fraction < 1.0f ? 1 : 0;
                    }
                }

                for (int i = 0; i < TREE_CAST_RAY_COUNT; ++i)
                {
                    Vector2 o = data.origins[i];
                    B2BoxCastInput input = new B2BoxCastInput();
                    input.box = new B2AABB(
                        new Vector2(o.X - TREE_CAST_BOX_EXTENT, o.Y - TREE_CAST_BOX_EXTENT),
                        new Vector2(o.X + TREE_CAST_BOX_EXTENT, o.Y + TREE_CAST_BOX_EXTENT));
                    input.translation = translations[i];
                    input.maxFraction = 1.0f;
                    context.fraction = 1.0f;
                    B2TreeStats castStats = b2DynamicTree_CastBox(tree, input, B2_DEFAULT_MASK_BITS, TreeCastBoxCallback, ref context);
                    stats.nodeVisits += castStats.nodeVisits;
                    stats.leafVisits += castStats.leafVisits;
                    hitCount += context.fraction < 1.0f ? 1 : 0;
                }
            }

            data.stats.nodeVisits += stats.nodeVisits;
            data.stats.leafVisits += stats.leafVisits;

            return (float)hitCount;
        }

        // Tile world benchmark. The TileWorld sample's terrain, a wall of rounded boxes whose height follows
        // a sine, on a static body every ten columns, with a box stack every twelfth cycle. Each step streams
        // the terrain, the leftmost ground body is destroyed and a new one continues the sine on the right,
        // then short rays and box overlaps are cast across the live span. A large static tree under churn,
        // the shape of a level that streams.
        private const float TILE_PERIOD = 40.0f;
        private const int TILE_CYCLE_COUNT = BENCHMARK_DEBUG ? 10 : 600;
        private const float TILE_GRID_SIZE = 1.0f;
        private const int TILE_COLUMNS_PER_BODY = 10;
        private const int TILE_QUERY_COUNT = BENCHMARK_DEBUG ? 50 : 500;
        private const float TILE_RAY_LENGTH = 25.0f;

        // Ten columns on one body, the column height from the sine at the column's world x
        private static B2BodyId CreateTileGround(B2WorldId worldId, float xBody)
        {
            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.position.X = xBody;
            B2BodyId groundId = b2CreateBody(worldId, bodyDef);

            B2ShapeDef shapeDef = b2DefaultShapeDef();
            shapeDef.invokeContactCreation = false;

            float omega = 2.0f * B2_PI / TILE_PERIOD;
            float xShape = 0.0f;
            for (int i = 0; i < TILE_COLUMNS_PER_BODY; ++i)
            {
                // roundf rounds halfway cases away from zero
                int columnCount = (int)MathF.Round(4.0f * MathF.Cos(omega * (xBody + xShape)), MidpointRounding.AwayFromZero) + 12;
                float y = 0.0f;
                for (int j = 0; j < columnCount; ++j)
                {
                    B2Polygon square = b2MakeOffsetBox(0.4f * TILE_GRID_SIZE, 0.4f * TILE_GRID_SIZE, new Vector2(xShape, y), b2Rot_identity);
                    square.radius = 0.1f;
                    b2CreatePolygonShape(groundId, shapeDef, square);
                    y += TILE_GRID_SIZE;
                }

                xShape += TILE_GRID_SIZE;
            }

            return groundId;
        }

        public static B2Capacity GetTileWorldCapacity()
        {
            return new B2Capacity
            {
                staticShapeCount = BENCHMARK_DEBUG ? 5300 : 320000,
                dynamicShapeCount = BENCHMARK_DEBUG ? 55 : 2200,
                staticBodyCount = BENCHMARK_DEBUG ? 44 : 2700,
                dynamicBodyCount = BENCHMARK_DEBUG ? 55 : 2200,
                contactCount = BENCHMARK_DEBUG ? 200 : 8800,
                arenaByteCount = (BENCHMARK_DEBUG ? 14 : 1300) * 1024,
            };
        }

        public static TileWorldData CreateTileWorld(B2WorldId worldId)
        {
            TileWorldData data = new TileWorldData();

            int gridCount = (int)(TILE_CYCLE_COUNT * TILE_PERIOD / TILE_GRID_SIZE);
            data.groundIds = new B2BodyId[gridCount / TILE_COLUMNS_PER_BODY];
            data.bodySpan = TILE_COLUMNS_PER_BODY * TILE_GRID_SIZE;
            data.xLeft = -0.5f * (TILE_CYCLE_COUNT * TILE_PERIOD);
            data.xNext = data.xLeft;
            data.groundHead = 0;

            for (int i = 0; i < data.groundIds.Length; ++i)
            {
                data.groundIds[i] = CreateTileGround(worldId, data.xNext);
                data.xNext += data.bodySpan;
            }

            // Box stacks in the valleys of every twelfth cycle, past the fifth of the span that streams out
            // during the run
            B2BodyDef bodyDef = b2DefaultBodyDef();
            bodyDef.type = B2BodyType.b2_dynamicBody;
            B2ShapeDef shapeDef = b2DefaultShapeDef();
            B2Polygon box = b2MakeBox(0.3f, 0.2f);

            for (int cycleIndex = TILE_CYCLE_COUNT / 5; cycleIndex < TILE_CYCLE_COUNT; cycleIndex += 12)
            {
                float xBase = (0.5f + cycleIndex) * TILE_PERIOD + data.xLeft;
                bodyDef.position.X = xBase - 3.0f;
                for (int i = 0; i < 10; ++i)
                {
                    bodyDef.position.Y = 10.0f;
                    for (int j = 0; j < 5; ++j)
                    {
                        B2BodyId bodyId = b2CreateBody(worldId, bodyDef);
                        b2CreatePolygonShape(bodyId, shapeDef, box);
                        bodyDef.position.Y += 0.5f;
                    }

                    bodyDef.position.X += 0.6f;
                }
            }

            return data;
        }

        public static float StepTileWorld(TileWorldData data, B2WorldId worldId, int stepCount)
        {
            // Stream one ground body, the leftmost goes and the sine continues on the right
            b2DestroyBody(data.groundIds[data.groundHead]);
            data.groundIds[data.groundHead] = CreateTileGround(worldId, data.xNext);
            data.groundHead = (data.groundHead + 1) % data.groundIds.Length;
            data.xNext += data.bodySpan;
            data.xLeft += data.bodySpan;

            // A fresh set of short rays and box overlaps across the live span each step
            uint state = 1234u + 7919u * (uint)stepCount;
            float span = data.groundIds.Length * data.bodySpan;
            B2QueryFilter filter = b2DefaultQueryFilter();
            B2AABB aabb = new B2AABB(new Vector2(-5.0f, -5.0f), new Vector2(5.0f, 5.0f));
            QueryContext context = new QueryContext();
            B2TreeStats stats = new B2TreeStats();
            int hitCount = 0;

            for (int i = 0; i < TILE_QUERY_COUNT; ++i)
            {
                float x = data.xLeft + QueryRandom(ref state, 0.0f, span);
                float y = QueryRandom(ref state, -2.0f, 18.0f);
                B2Pos origin = new B2Pos(x, y);
                float angle = QueryRandom(ref state, 0.0f, 2.0f * B2_PI);
                Vector2 translation = new Vector2(TILE_RAY_LENGTH * MathF.Cos(angle), TILE_RAY_LENGTH * MathF.Sin(angle));

                B2RayResult result = b2World_CastRayClosest(worldId, origin, translation, filter);
                stats.nodeVisits += result.nodeVisits;
                stats.leafVisits += result.leafVisits;
                hitCount += result.hit ? 1 : 0;

                context.overlapCount = 0;
                B2TreeStats overlapStats = b2World_OverlapAABB(worldId, origin, aabb, filter, QueryOverlapCount, context);
                stats.nodeVisits += overlapStats.nodeVisits;
                stats.leafVisits += overlapStats.leafVisits;
                hitCount += context.overlapCount;
            }

            data.stats.nodeVisits += stats.nodeVisits;
            data.stats.leafVisits += stats.leafVisits;

            return (float)hitCount;
        }
    }
}
