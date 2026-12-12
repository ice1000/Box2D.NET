// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;
using Box2D.NET.Shared;
using static Box2D.NET.Shared.Benchmarks;
using static Box2D.NET.Samples.Graphics.Draws;

namespace Box2D.NET.Samples.Samples.Benchmarks;

public class BenchmarkBuoyancy : Sample
{
    private static readonly int SampleBenchmarkBuoyancy = SampleFactory.Shared.RegisterSampleWithCapacity("Benchmark", "Buoyancy", Create, GetCapacity);

    private readonly BuoyancyData m_buoyancyData;

    private static Sample Create(SampleContext context)
    {
        return new BenchmarkBuoyancy(context);
    }

    private static B2Capacity GetCapacity()
    {
        return GetBuoyancyCapacity();
    }

    public BenchmarkBuoyancy(SampleContext context) : base(context)
    {
        if (m_context.restart == false)
        {
            m_context.camera.center = new Vector2(0.0f, 30.0f);
            m_context.camera.zoom = 60.0f;
        }

        m_buoyancyData = CreateBuoyancy(m_worldId);
    }

    public override void Step()
    {
        if (m_context.pause == false || m_context.singleStep == true)
        {
            StepBuoyancy(m_buoyancyData, m_worldId, m_stepCount);
        }

        base.Step();
    }

    public override void Draw()
    {
        base.Draw();

        B2Plane plane = m_buoyancyData.waterPlane;
        float halfWidth = BUOYANCY_HALF_WIDTH;
        float leftHeight = (plane.offset + plane.normal.X * halfWidth) / plane.normal.Y;
        float rightHeight = (plane.offset - plane.normal.X * halfWidth) / plane.normal.Y;
        DrawLine(m_draw, new Vector2(-halfWidth, leftHeight), new Vector2(halfWidth, rightHeight), B2HexColor.b2_colorAqua);
    }
}
