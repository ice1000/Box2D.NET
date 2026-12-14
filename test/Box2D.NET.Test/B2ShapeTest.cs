// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System;
using System.Numerics;
using NUnit.Framework;
using static Box2D.NET.B2Geometries;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Hulls;
using static Box2D.NET.Test.Helpers.B2TestHelper;

namespace Box2D.NET.Test;

public class B2ShapeTest
{
    private B2Capsule capsule = new B2Capsule(new Vector2(-1.0f, 0.0f), new Vector2(1.0f, 0.0f), 1.0f);
    private B2Circle circle = new B2Circle(new Vector2(1.0f, 0.0f), 1.0f);
    private B2Polygon box = b2MakeBox(1.0f, 1.0f);
    private B2Segment segment = new B2Segment(new Vector2(0.0f, 1.0f), new Vector2(0.0f, -1.0f));

    public const int N = 4;


    [Test]
    public void ShapeMassTest()
    {
        {
            B2MassData md = b2ComputeCircleMass(circle, 1.0f);
            EnsureSmall(md.mass - B2_PI, FLT_EPSILON);
            Assert.That(md.center.X, Is.EqualTo(1.0f));
            Assert.That(md.center.Y, Is.EqualTo(0.0f));
            EnsureSmall(md.rotationalInertia - 0.5f * B2_PI, FLT_EPSILON);
        }

        {
            float radius = capsule.radius;
            float length = b2Distance(capsule.center1, capsule.center2);

            B2MassData md = b2ComputeCapsuleMass(capsule, 1.0f);

            // Box that full contains capsule
            B2Polygon r = b2MakeBox(radius + 0.5f * length, radius);
            B2MassData mdr = b2ComputePolygonMass(r, 1.0f);

            // Approximate capsule using convex hull
            Vector2[] points = new Vector2[2 * N];
            float d = B2_PI / (N - 1.0f);
            float angle = -0.5f * B2_PI;
            for (int i = 0; i < N; ++i)
            {
                points[i].X = 1.0f + radius * MathF.Cos(angle);
                points[i].Y = radius * MathF.Sin(angle);
                angle += d;
            }

            angle = 0.5f * B2_PI;
            for (int i = N; i < 2 * N; ++i)
            {
                points[i].X = -1.0f + radius * MathF.Cos(angle);
                points[i].Y = radius * MathF.Sin(angle);
                angle += d;
            }

            B2Hull hull = b2ComputeHull(points, 2 * N);
            B2Polygon ac = b2MakePolygon(hull, 0.0f);
            B2MassData ma = b2ComputePolygonMass(ac, 1.0f);

            Assert.That(ma.mass < md.mass && md.mass < mdr.mass);
            Assert.That(ma.rotationalInertia < md.rotationalInertia && md.rotationalInertia < mdr.rotationalInertia);
        }

        {
            B2MassData md = b2ComputePolygonMass(box, 1.0f);
            EnsureSmall(md.mass - 4.0f, FLT_EPSILON);
            EnsureSmall(md.center.X, FLT_EPSILON);
            EnsureSmall(md.center.Y, FLT_EPSILON);
            EnsureSmall(md.rotationalInertia - 8.0f / 3.0f, 2.0f * FLT_EPSILON);
        }

        {
            Vector2 offset = new Vector2(0.4f, -0.7f);
            B2Polygon b1 = b2MakeBox(0.25f, 0.5f);
            B2Polygon b2 = b2MakeOffsetBox(0.25f, 0.5f, offset, b2Rot_identity);

            B2MassData m1 = b2ComputePolygonMass(b1, 1.0f);
            B2MassData m2 = b2ComputePolygonMass(b2, 1.0f);

            EnsureSmall(m1.mass - m2.mass, FLT_EPSILON);
            EnsureSmall(m1.rotationalInertia - m2.rotationalInertia, FLT_EPSILON);
            EnsureSmall(m2.center.X - offset.X, FLT_EPSILON);
            EnsureSmall(m2.center.Y - offset.Y, FLT_EPSILON);
        }
    }

    [Test]
    public void ShapeAABBTest()
    {
        {
            B2AABB b = b2ComputeCircleBounds(circle, b2WorldTransform_identity);
            EnsureSmall(b.lowerBound.X, FLT_EPSILON);
            EnsureSmall(b.lowerBound.Y + 1.0f, FLT_EPSILON);
            EnsureSmall(b.upperBound.X - 2.0f, FLT_EPSILON);
            EnsureSmall(b.upperBound.Y - 1.0f, FLT_EPSILON);
        }

        {
            B2AABB b = b2ComputePolygonBounds(box, b2WorldTransform_identity);
            EnsureSmall(b.lowerBound.X + 1.0f, FLT_EPSILON);
            EnsureSmall(b.lowerBound.Y + 1.0f, FLT_EPSILON);
            EnsureSmall(b.upperBound.X - 1.0f, FLT_EPSILON);
            EnsureSmall(b.upperBound.Y - 1.0f, FLT_EPSILON);
        }

        {
            B2AABB b = b2ComputeSegmentBounds(segment, b2WorldTransform_identity);
            EnsureSmall(b.lowerBound.X, FLT_EPSILON);
            EnsureSmall(b.lowerBound.Y + 1.0f, FLT_EPSILON);
            EnsureSmall(b.upperBound.X, FLT_EPSILON);
            EnsureSmall(b.upperBound.Y - 1.0f, FLT_EPSILON);
        }
    }

    [Test]
    public void PointInShapeTest()
    {
        Vector2 p1 = new Vector2(0.5f, 0.5f);
        Vector2 p2 = new Vector2(4.0f, -4.0f);

        {
            bool hit;
            hit = b2PointInCircle(circle, p1);
            Assert.That(hit, Is.EqualTo(true));
            hit = b2PointInCircle(circle, p2);
            Assert.That(hit, Is.EqualTo(false));
        }

        {
            bool hit;
            hit = b2PointInPolygon(ref box, p1);
            Assert.That(hit, Is.EqualTo(true));
            hit = b2PointInPolygon(ref box, p2);
            Assert.That(hit, Is.EqualTo(false));
        }
    }

    [Test]
    public void RayCastShapeTest()
    {
        B2RayCastInput input = new B2RayCastInput(new Vector2(-4.0f, 0.0f), new Vector2(8.0f, 0.0f), 1.0f);

        {
            B2CastOutput output = b2CastRayCircle(circle, input);
            Assert.That(output.hit);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
            EnsureSmall(output.fraction - 0.5f, FLT_EPSILON);
        }

        {
            B2CastOutput output = b2CastRayPolygon(ref box, input);
            Assert.That(output.hit);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
            EnsureSmall(output.fraction - 3.0f / 8.0f, FLT_EPSILON);
        }

        {
            B2CastOutput output = b2CastRaySegment(segment, input, true);
            Assert.That(output.hit);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
            EnsureSmall(output.fraction - 0.5f, FLT_EPSILON);
        }
    }
}
