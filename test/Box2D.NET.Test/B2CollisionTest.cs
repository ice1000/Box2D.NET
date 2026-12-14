// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using NUnit.Framework;
using static Box2D.NET.B2AABBs;
using static Box2D.NET.B2MathFunction;
using System;
using System.Numerics;
using static Box2D.NET.B2Geometries;
using static Box2D.NET.B2Manifolds;
using static Box2D.NET.Test.Helpers.B2TestHelper;

namespace Box2D.NET.Test;

public class B2CollisionTest
{
    [Test]
    public void AABBTest()
    {
        B2AABB a;
        a.lowerBound = new Vector2(-1.0f, -1.0f);
        a.upperBound = new Vector2(-2.0f, -2.0f);

        Assert.That(b2IsValidAABB(a), Is.EqualTo(false));

        a.upperBound = new Vector2(1.0f, 1.0f);
        Assert.That(b2IsValidAABB(a), Is.EqualTo(true));

        B2AABB b = new B2AABB(new Vector2(2.0f, 2.0f), new Vector2(4.0f, 4.0f));
        Assert.That(b2AABB_Overlaps(a, b), Is.EqualTo(false));
        Assert.That(b2AABB_Contains(a, b), Is.EqualTo(false));
    }


    [Test]
    public void AABBRayCastTest()
    {
        // Test AABB centered at origin with bounds [-1, -1] to [1, 1]
        B2AABB aabb = new B2AABB(new Vector2(-1.0f, -1.0f), new Vector2(1.0f, 1.0f));

        // Test 1: Ray hits AABB from left side
        {
            Vector2 p1 = new Vector2(-3.0f, 0.0f);
            Vector2 p2 = new Vector2(3.0f, 0.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 1.0f / 3.0f, FLT_EPSILON);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
            EnsureSmall(output.point.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.point.Y, FLT_EPSILON);
        }

        // Test 2: Ray hits AABB from right side
        {
            Vector2 p1 = new Vector2(3.0f, 0.0f);
            Vector2 p2 = new Vector2(-3.0f, 0.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 1.0f / 3.0f, FLT_EPSILON);
            EnsureSmall(output.normal.X - 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
            EnsureSmall(output.point.X - 1.0f, FLT_EPSILON);
            EnsureSmall(output.point.Y, FLT_EPSILON);
        }

        // Test 3: Ray hits AABB from bottom
        {
            Vector2 p1 = new Vector2(0.0f, -3.0f);
            Vector2 p2 = new Vector2(0.0f, 3.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 1.0f / 3.0f, FLT_EPSILON);
            EnsureSmall(output.normal.X, FLT_EPSILON);
            EnsureSmall(output.normal.Y + 1.0f, FLT_EPSILON);
            EnsureSmall(output.point.X, FLT_EPSILON);
            EnsureSmall(output.point.Y + 1.0f, FLT_EPSILON);
        }

        // Test 4: Ray hits AABB from top
        {
            Vector2 p1 = new Vector2(0.0f, 3.0f);
            Vector2 p2 = new Vector2(0.0f, -3.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 1.0f / 3.0f, FLT_EPSILON);
            EnsureSmall(output.normal.X, FLT_EPSILON);
            EnsureSmall(output.normal.Y - 1.0f, FLT_EPSILON);
            EnsureSmall(output.point.X, FLT_EPSILON);
            EnsureSmall(output.point.Y - 1.0f, FLT_EPSILON);
        }

        // Test 5: Ray misses AABB completely (parallel to x-axis)
        {
            Vector2 p1 = new Vector2(-3.0f, 2.0f);
            Vector2 p2 = new Vector2(3.0f, 2.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.False);
        }

        // Test 6: Ray misses AABB completely (parallel to y-axis)
        {
            Vector2 p1 = new Vector2(2.0f, -3.0f);
            Vector2 p2 = new Vector2(2.0f, 3.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.False);
        }

        // Test 7: Ray starts inside AABB
        {
            Vector2 p1 = new Vector2(0.0f, 0.0f);
            Vector2 p2 = new Vector2(2.0f, 0.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.False);
        }

        // Test 8: Ray hits corner of AABB (diagonal ray)
        {
            Vector2 p1 = new Vector2(-2.0f, -2.0f);
            Vector2 p2 = new Vector2(2.0f, 2.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 0.25f, FLT_EPSILON);
            // Normal should be either (-1, 0) or (0, -1) depending on which edge is hit first
            Assert.That((output.normal.X == -1.0f && output.normal.Y == 0.0f) || (output.normal.X == 0.0f && output.normal.Y == -1.0f), Is.True);
        }

        // Test 9: Ray parallel to AABB edge but outside
        {
            Vector2 p1 = new Vector2(-2.0f, 1.5f);
            Vector2 p2 = new Vector2(2.0f, 1.5f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.False);
        }

        // Test 10: Ray parallel to AABB edge and exactly on boundary
        {
            Vector2 p1 = new Vector2(-2.0f, 1.0f);
            Vector2 p2 = new Vector2(2.0f, 1.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 0.25f, FLT_EPSILON);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
        }

        // Test 11: Very short ray that doesn't reach AABB
        {
            Vector2 p1 = new Vector2(-3.0f, 0.0f);
            Vector2 p2 = new Vector2(-2.5f, 0.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.False);
        }

        // Test 12: Zero-length ray (degenerate case)
        {
            Vector2 p1 = new Vector2(0.0f, 0.0f);
            Vector2 p2 = new Vector2(0.0f, 0.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.False);
        }

        // Test 13: Ray hits AABB at exact boundary condition (t = 1.0)
        {
            Vector2 p1 = new Vector2(-2.0f, 0.0f);
            Vector2 p2 = new Vector2(-1.0f, 0.0f);
            B2CastOutput output = b2AABB_RayCast(aabb, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
        }

        // Test 14: Different AABB position (not centered at origin)
        {
            B2AABB offsetAABB = new B2AABB(new Vector2(2.0f, 3.0f), new Vector2(4.0f, 5.0f));
            Vector2 p1 = new Vector2(0.0f, 4.0f);
            Vector2 p2 = new Vector2(6.0f, 4.0f);
            B2CastOutput output = b2AABB_RayCast(offsetAABB, p1, p2);

            Assert.That(output.hit, Is.True);
            EnsureSmall(output.fraction - 1.0f / 3.0f, FLT_EPSILON);
            EnsureSmall(output.normal.X + 1.0f, FLT_EPSILON);
            EnsureSmall(output.normal.Y, FLT_EPSILON);
            EnsureSmall(output.point.X - 2.0f, FLT_EPSILON);
            EnsureSmall(output.point.Y - 4.0f, FLT_EPSILON);
        }
    }

    // The narrow phase differences the two world positions in double then works in frame A, so a
    // manifold far from the origin must match the same manifold at the origin. Box2D.NET is single
    // precision only, so only the origin half of the upstream test is ported.
    [Test]
    public void LargeWorldManifoldTest()
    {
        B2Polygon boxA = b2MakeBox(0.5f, 0.5f);
        B2Polygon boxB = b2MakeBox(0.5f, 0.5f);

        // Centers 0.9 apart so the boxes overlap by 0.1 along x
        Vector2 sep = new Vector2(0.9f, 0.0f);

        B2WorldTransform xfAo = b2WorldTransform_identity;
        B2WorldTransform xfBo = new B2WorldTransform(b2OffsetPos(b2Pos_zero, sep), b2Rot_identity);
        B2LocalManifold mOrigin = b2CollidePolygons(boxA, boxB, b2InvMulWorldTransforms(xfAo, xfBo));

        Assert.That(mOrigin.pointCount, Is.EqualTo(2));
        EnsureSmall(mOrigin.points[0].separation + 0.1f, 0.01f);
        EnsureSmall(mOrigin.points[1].separation + 0.1f, 0.01f);
    }

    // Broad-phase AABBs are built in double and narrowed to float with directed outward rounding.
    // Only the origin half of the upstream test applies to single precision.
    [Test]
    public void LargeWorldAABBTest()
    {
        // Rounded box: 0.5 half extents plus 0.1 radius, so the tight extent is 0.6 each way
        B2Polygon box = b2MakeRoundedBox(0.5f, 0.5f, 0.1f);

        B2AABB aabbOrigin = b2ComputePolygonBounds(box, b2WorldTransform_identity);
        EnsureSmall(aabbOrigin.lowerBound.X + 0.6f, FLT_EPSILON);
        EnsureSmall(aabbOrigin.lowerBound.Y + 0.6f, FLT_EPSILON);
        EnsureSmall(aabbOrigin.upperBound.X - 0.6f, FLT_EPSILON);
        EnsureSmall(aabbOrigin.upperBound.Y - 0.6f, FLT_EPSILON);
    }
}
