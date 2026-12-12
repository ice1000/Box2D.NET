// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Numerics;
using ImGuiNET;
using static Box2D.NET.B2Types;
using static Box2D.NET.B2Bodies;
using static Box2D.NET.B2Shapes;
using static Box2D.NET.B2Geometries;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.Shared.RandomSupports;
using static Box2D.NET.Samples.Graphics.Draws;

namespace Box2D.NET.Samples.Samples.Shapes;

// Shapes of mixed density dropped into a tank. Each step applies buoyancy and drag from a water
// plane that can be raised, tilted, and given a current. Bodies denser than the water sink.
public class Buoyancy : Sample
{
    private static readonly int SampleBuoyancy = SampleFactory.Shared.RegisterSample("Shapes", "Buoyancy", Create);

    private const int m_maxCount = 200;
    private const int m_dropCount = 20;
    private const float m_halfWidth = 10.0f;
    private const float m_height = 14.0f;

    private B2BodyId[] m_bodyIds = new B2BodyId[m_maxCount];
    private int m_bodyCount;
    private float m_waterLevel;
    private float m_waterDensity;
    private float m_current;
    private float m_linearDrag;
    private float m_angularDrag;
    private bool m_wake;

    private static Sample Create(SampleContext context)
    {
        return new Buoyancy(context);
    }

    public Buoyancy(SampleContext context) : base(context)
    {
        if (m_context.restart == false)
        {
            m_context.camera.center = new Vector2(0.0f, 6.0f);
            m_context.camera.zoom = 9.0f;
        }

        {
            B2BodyDef bodyDef = b2DefaultBodyDef();
            B2BodyId groundId = b2CreateBody(m_worldId, bodyDef);

            B2ShapeDef shapeDef = b2DefaultShapeDef();
            B2Segment floor = new B2Segment(new Vector2(-m_halfWidth, 0.0f), new Vector2(m_halfWidth, 0.0f));
            b2CreateSegmentShape(groundId, shapeDef, floor);

            B2Segment leftWall = new B2Segment(new Vector2(-m_halfWidth, 0.0f), new Vector2(-m_halfWidth, m_height));
            b2CreateSegmentShape(groundId, shapeDef, leftWall);

            B2Segment rightWall = new B2Segment(new Vector2(m_halfWidth, 0.0f), new Vector2(m_halfWidth, m_height));
            b2CreateSegmentShape(groundId, shapeDef, rightWall);
        }

        m_waterLevel = 6.0f;
        m_waterDensity = 2.0f;
        m_current = 0.0f;
        m_linearDrag = 4.0f;
        m_angularDrag = 4.0f;
        m_wake = true;
        m_bodyCount = 0;

        Drop();
    }

    private void Drop()
    {
        B2BodyDef bodyDef = b2DefaultBodyDef();
        bodyDef.type = B2BodyType.b2_dynamicBody;

        B2ShapeDef shapeDef = b2DefaultShapeDef();

        // Relative to the default water density, so some float high, some float low, and some sink
        float[] densities = { 0.5f, 1.0f, 1.5f, 3.0f };

        for (int i = 0; i < m_dropCount && m_bodyCount < m_maxCount; ++i)
        {
            bodyDef.position = new B2Pos(RandomFloatRange(-0.8f * m_halfWidth, 0.8f * m_halfWidth), RandomFloatRange(12.0f, 16.0f));
            bodyDef.rotation = b2MakeRot(RandomFloatRange(-B2_PI, B2_PI));
            B2BodyId bodyId = b2CreateBody(m_worldId, bodyDef);

            shapeDef.density = densities[RandomIntRange(0, 3)];

            int type = RandomIntRange(0, 4);
            float scale = RandomFloatRange(0.25f, 0.6f);
            if (type == 0)
            {
                B2Circle circle = new B2Circle(new Vector2(0.0f, 0.0f), scale);
                b2CreateCircleShape(bodyId, shapeDef, circle);
            }
            else if (type == 1)
            {
                B2Capsule capsule = new B2Capsule(new Vector2(-scale, 0.0f), new Vector2(scale, 0.0f), 0.5f * scale);
                b2CreateCapsuleShape(bodyId, shapeDef, capsule);
            }
            else if (type == 2)
            {
                B2Polygon box = b2MakeBox(2.0f * scale, 0.5f * scale);
                b2CreatePolygonShape(bodyId, shapeDef, box);
            }
            else if (type == 3)
            {
                B2Polygon box = b2MakeRoundedBox(scale, 0.5f * scale, 0.25f * scale);
                b2CreatePolygonShape(bodyId, shapeDef, box);
            }
            else
            {
                B2Polygon polygon = RandomPolygon(1.5f * scale);
                b2CreatePolygonShape(bodyId, shapeDef, polygon);
            }

            m_bodyIds[m_bodyCount++] = bodyId;
        }
    }

    private B2Plane GetWaterPlane()
    {
        Vector2 normal = new Vector2(0.0f, 1.0f);
        return new B2Plane(normal, normal.Y * m_waterLevel);
    }

    public override bool DrawControls()
    {
        ImGui.PushItemWidth(6.0f * ImGui.GetFontSize());

        // Calm water lets bodies sleep, so changing the water wakes them
        if (ImGui.SliderFloat("Level", ref m_waterLevel, 0.0f, 12.0f, "%.1f"))
        {
            m_wake = true;
        }

        if (ImGui.SliderFloat("Density", ref m_waterDensity, 0.0f, 5.0f, "%.2f"))
        {
            m_wake = true;
        }

        if (ImGui.SliderFloat("Current", ref m_current, -5.0f, 5.0f, "%.1f"))
        {
            m_wake = true;
        }

        ImGui.SliderFloat("Linear Drag", ref m_linearDrag, 0.0f, 5.0f, "%.2f");
        ImGui.SliderFloat("Angular Drag", ref m_angularDrag, 0.0f, 5.0f, "%.2f");

        if (ImGui.Button("Drop"))
        {
            Drop();
        }

        ImGui.PopItemWidth();

        return true;
    }

    public override void Step()
    {
        if (m_context.pause == false || m_context.singleStep == true)
        {
            B2Plane plane = GetWaterPlane();
            B2Pos waterPosition = new B2Pos(0.0f, m_waterLevel);
            Vector2 current = new Vector2(m_current, 0.0f);

            for (int i = 0; i < m_bodyCount; ++i)
            {
                B2FixedArray1<B2ShapeId> tempShapeIds = new B2FixedArray1<B2ShapeId>();
                Span<B2ShapeId> shapeIds = tempShapeIds.AsSpan();
                int count = b2Body_GetShapes(m_bodyIds[i], shapeIds, 1);
                for (int j = 0; j < count; ++j)
                {
                    b2Shape_ApplyBuoyancy(shapeIds[j], plane.normal, waterPosition, m_waterDensity, current, m_linearDrag,
                        m_angularDrag, m_wake);
                }
            }

            m_wake = false;
        }

        base.Step();
    }

    public override void Draw()
    {
        base.Draw();

        B2Plane plane = GetWaterPlane();
        float leftHeight = (plane.offset + plane.normal.X * m_halfWidth) / plane.normal.Y;
        float rightHeight = (plane.offset - plane.normal.X * m_halfWidth) / plane.normal.Y;
        leftHeight = b2ClampFloat(leftHeight, 0.0f, m_height);
        rightHeight = b2ClampFloat(rightHeight, 0.0f, m_height);

        Span<Vector2> water = stackalloc Vector2[4]
        {
            new Vector2(-m_halfWidth, 0.0f),
            new Vector2(m_halfWidth, 0.0f),
            new Vector2(m_halfWidth, rightHeight),
            new Vector2(-m_halfWidth, leftHeight),
        };
        DrawSolidPolygon(m_draw, b2Transform_identity, water, 4, 0.0f, B2HexColor.b2_colorDodgerBlue);
        DrawLine(m_draw, new Vector2(-m_halfWidth, leftHeight), new Vector2(m_halfWidth, rightHeight), B2HexColor.b2_colorAqua);

        DrawScreenTextLine($"bodies {m_bodyCount} / {m_maxCount}");
    }
}
