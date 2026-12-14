// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;
using NUnit.Framework;
using static Box2D.NET.B2MathFunction;
using static Box2D.NET.B2Distances;
using static Box2D.NET.B2Constants;
using static Box2D.NET.Test.Helpers.B2TestHelper;

namespace Box2D.NET.Test;

public class B2DistanceTest
{
    [Test]
    public void SegmentDistanceTest()
    {
        Vector2 p1 = new Vector2(-1.0f, -1.0f);
        Vector2 q1 = new Vector2(-1.0f, 1.0f);
        Vector2 p2 = new Vector2(2.0f, 0.0f);
        Vector2 q2 = new Vector2(1.0f, 0.0f);

        B2SegmentDistanceResult result = b2ComputeSegmentDistance(p1, q1, p2, q2);

        EnsureSmall(result.fraction1 - 0.5f, FLT_EPSILON);
        EnsureSmall(result.fraction2 - 1.0f, FLT_EPSILON);
        EnsureSmall(result.closest1.X + 1.0f, FLT_EPSILON);
        EnsureSmall(result.closest1.Y, FLT_EPSILON);
        EnsureSmall(result.closest2.X - 1.0f, FLT_EPSILON);
        EnsureSmall(result.closest2.Y, FLT_EPSILON);
        EnsureSmall(result.distanceSquared - 4.0f, FLT_EPSILON);
    }

    [Test]
    public void ShapeDistanceTest()
    {
        Vector2[] vas =
        [
            new Vector2(-1.0f, -1.0f),
            new Vector2(1.0f, -1.0f),
            new Vector2(1.0f, 1.0f),
            new Vector2(-1.0f, 1.0f)
        ];
        Vector2[] vbs =
        [
            new Vector2(2.0f, -1.0f),
            new Vector2(2.0f, 1.0f)
        ];

        B2DistanceInput input = new B2DistanceInput();
        input.proxyA = b2MakeProxy(vas, vas.Length, 0.0f);
        input.proxyB = b2MakeProxy(vbs, vbs.Length, 0.0f);
        input.transform = b2Transform_identity;
        input.useRadii = false;

        B2SimplexCache cache = new B2SimplexCache();
        B2DistanceOutput output = b2ComputeShapeDistance(ref input, ref cache, null, 0);

        EnsureSmall(output.distance - 1.0f, FLT_EPSILON);
    }

    [Test]
    public void ShapeCastTest()
    {
        Vector2[] vas =
        [
            new Vector2(-1.0f, -1.0f),
            new Vector2(1.0f, -1.0f),
            new Vector2(1.0f, 1.0f),
            new Vector2(-1.0f, 1.0f)
        ];

        Vector2[] vbs =
        [
            new Vector2(2.0f, -1.0f),
            new Vector2(2.0f, 1.0f)
        ];

        B2ShapeCastPairInput input = new B2ShapeCastPairInput();
        input.proxyA = b2MakeProxy(vas, vas.Length, 0.0f);
        input.proxyB = b2MakeProxy(vbs, vbs.Length, 0.0f);
        input.transform = b2Transform_identity;
        input.translationB = new Vector2(-2.0f, 0.0f);
        input.maxFraction = 1.0f;
        input.canEncroach = false;

        B2CastOutput output = b2CastShape(input);

        Assert.That(output.hit);
        EnsureSmall(output.fraction - 0.5f, 0.005f);
    }

    // A thin plank and a point a linear slop off the middle of its short end face. The closest feature
    // is that end face, so GJK finishes on a two point simplex spanning it.
    //
    // b2SolveSimplex2 hands back a search direction of magnitude 2 * distance * edge^2, which the
    // caller weighs against an absolute epsilon. That test is cubic in length, so it gives out on
    // short edges: below an edge of about 3.5 mm at default length units it declares the shapes
    // overlapped and returns a zero distance with no normal, though they are plainly apart.
    [Test]
    public void ShapeDistanceShortEdgeTest()
    {
        float halfThickness = 0.0016f;

        Vector2[] corners =
        [
            new Vector2(-0.5f, -halfThickness),
            new Vector2(0.5f, -halfThickness),
            new Vector2(0.5f, halfThickness),
            new Vector2(-0.5f, halfThickness),
        ];

        Vector2[] point = [new Vector2(0.5f + B2_LINEAR_SLOP, 0.0f)];

        B2DistanceInput input = new B2DistanceInput();
        input.proxyA = b2MakeProxy(corners, corners.Length, 0.0f);
        input.proxyB = b2MakeProxy(point, 1, 0.0f);
        input.transform = b2Transform_identity;
        input.useRadii = false;

        B2SimplexCache cache = new B2SimplexCache();
        B2DistanceOutput output = b2ComputeShapeDistance(ref input, ref cache, null, 0);

        Assert.That(output.distance, Is.GreaterThan(0.0f));
        Assert.That(b2IsNormalized(output.normal));
        EnsureSmall(output.distance - B2_LINEAR_SLOP, 1e-6f);
    }

    // The same false overlap seen through b2CastShape, which is how it was reported.
    //
    // Conservative advancement stops the cores a target apart and target is at least a linear slop, so
    // the query can never legitimately answer overlap after the first iteration. Here iteration 1 does,
    // and b2CastShape has no fallback: it trips
    // B2_ASSERT(distanceOutput.distance > 0.0f && b2IsNormalized(distanceOutput.normal)).
    //
    // Upstream still compiles this out with B2_SHORT_EDGE_CAST_REPRO, but the native test passes when
    // that is turned on, so it runs here as a regular test.
    [Test]
    public void ShapeCastShortEdgeTest()
    {
        float halfThickness = 0.0002f;

        Vector2[] corners =
        [
            new Vector2(-0.5f, -halfThickness),
            new Vector2(0.5f, -halfThickness),
            new Vector2(0.5f, halfThickness),
            new Vector2(-0.5f, halfThickness),
        ];

        // falls past the end of the plank and drifts into it, so the second query lands on the end face
        Vector2[] start = [new Vector2(0.506f, 0.0035f)];

        B2ShapeCastPairInput input = new B2ShapeCastPairInput();
        input.proxyA = b2MakeProxy(corners, corners.Length, 0.0f);
        input.proxyB = b2MakeProxy(start, 1, 0.0f);
        input.transform = b2Transform_identity;
        input.translationB = new Vector2(-0.01f, -0.5f);
        input.maxFraction = 1.0f;
        input.canEncroach = false;

        B2CastOutput output = b2CastShape(input);

        Assert.That(output.hit == false || b2IsNormalized(output.normal));
    }

    [Test]
    public void TimeOfImpactTest()
    {
        Vector2[] vas =
        [
            new Vector2(-1.0f, -1.0f),
            new Vector2(1.0f, -1.0f),
            new Vector2(1.0f, 1.0f),
            new Vector2(-1.0f, 1.0f)
        ];

        Vector2[] vbs =
        [
            new Vector2(2.0f, -1.0f),
            new Vector2(2.0f, 1.0f)
        ];

        B2TOIInput input = new B2TOIInput();
        input.proxyA = b2MakeProxy(vas, vas.Length, 0.0f);
        input.proxyB = b2MakeProxy(vbs, vbs.Length, 0.0f);
        input.sweepA = new B2Sweep(Vector2Zero, Vector2Zero, Vector2Zero, b2Rot_identity, b2Rot_identity);
        input.sweepB = new B2Sweep(Vector2Zero, Vector2Zero, new Vector2(-2.0f, 0.0f), b2Rot_identity, b2Rot_identity);
        input.maxFraction = 1.0f;

        B2TOIOutput output = b2ComputeTimeOfImpact(input);

        Assert.That(output.state, Is.EqualTo(B2TOIState.b2_toiStateHit));
        EnsureSmall(output.fraction - 0.5f, 0.005f);
    }
}
