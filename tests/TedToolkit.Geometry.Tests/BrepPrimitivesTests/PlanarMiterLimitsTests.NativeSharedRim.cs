// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class PlanarMiterLimitsTests
{
    [Test]
    public async Task Should_keep_both_native_rim_edges_on_the_shallow_untrimmed_joint()
    {
        var angle = double.DegreesToRadians(.001);
        var path = Lines(default, new(10, 0, 0), new(10 + 10 * Math.Cos(angle), 10 * Math.Sin(angle), 0));
        var body = BrepPrimitives.CreateSweepAlongPlanarPath([Profile(1)], path, tolerance: 1e-3);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(4);
        await Assert.That(body.Edges.Length).IsEqualTo(6);
        await Assert.That(body.Vertices.Length).IsEqualTo(4);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        // The separately swept walls share two joined rims. Each cap shares one edge with its wall.
        var facePairs = from firstFace in Enumerable.Range(0, body.Faces.Length)
                        from secondFace in Enumerable.Range(firstFace + 1, body.Faces.Length - firstFace - 1)
                        let common = body.GetFaceEdgeIds(new(firstFace)).Intersect(body.GetFaceEdgeIds(new(secondFace))).ToArray()
                        where common.Length == 2
                        select common;
        var wallRims = facePairs.Single();
        var first = body.GetEdge(wallRims[0]);
        var second = body.GetEdge(wallRims[1]);
        var shared = new[] { first.StartVertex, first.EndVertex }.Intersect([second.StartVertex, second.EndVertex]).ToArray();
        await Assert.That(shared.Length).IsEqualTo(2);
        var split = shared.Select(id => body.GetVertex(id!.Value)).MinBy(vertex => vertex.Point.Z);
        // Fixed SolidCore d8b62e4e, planar-path sweep after its lamina stitch and both cleanup passes.
        await Assert.That(split.Point.X).IsEqualTo(9.999998412072808).Within(1e-8);
        await Assert.That(split.Point.Y).IsEqualTo(.18196305238488816).Within(1e-8);
        await Assert.That(split.Point.Z).IsEqualTo(-.9833053684190539).Within(1e-8);

        var shorter = first.Interval.Length < second.Interval.Length ? first : second;
        var longer = first.Interval.Length > second.Interval.Length ? first : second;
        await Assert.That(longer.Tolerance).IsEqualTo(3.49050683889741767e-5).Within(1e-12);
        await Assert.That(split.Tolerance).IsEqualTo(longer.Tolerance).Within(1e-12);
        await Assert.That(longer.Interval.Min).IsEqualTo(0d).Within(1e-12);
        await Assert.That(longer.Interval.Max).IsEqualTo(.7812499999999999).Within(1e-12);
        var longId = first.Interval.Length > second.Interval.Length ? wallRims[0] : wallRims[1];
        var lifts = new List<(Point3d Seam, Point3d Lower, int Degree)>();
        for (var faceIndex = 0; faceIndex < body.Faces.Length; faceIndex++)
        {
            var side = new BrepFaceUse(new(faceIndex), false);
            var face = body.GetFace(side.Face);
            foreach (var loop in face.Loops.ToArray())
            for (var index = 0; index < body.GetLoop(loop).TrimCount; index++)
            {
                var trim = body.GetLoopTrim(side, loop, index);
                if (trim.Edge != longId)
                    continue;
                var seamUv = body.EvaluateParameterTrim(trim, trim.IsReversed ? 1 : 0);
                var lowerUv = body.EvaluateParameterTrim(trim, trim.IsReversed ? 0 : 1);
                var degree = trim.ParameterCurve switch
                {
                    HomogeneousBSplineCurve2d rational => rational.Degree,
                    BSplineCurve linear => linear.Degree,
                    _ => 0,
                };
                lifts.Add((face.Surface.Evaluate(seamUv.X, seamUv.Y), face.Surface.Evaluate(lowerUv.X, lowerUv.Y), degree));
            }
        }
        var ordered = lifts.OrderBy(lift => lift.Lower.X).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(2);
        await Assert.That(ordered[0].Degree).IsEqualTo(1);
        await Assert.That(ordered[1].Degree).IsEqualTo(4);
        await CheckLift(ordered[0].Seam, new(9.99998254670748, .9999999998476913, 1.1102230246251565e-16));
        await CheckLift(ordered[0].Lower, new(9.99999682414562, .18196305238442934, -.9833053684165743));
        await CheckLift(ordered[1].Seam, new(9.99998254670748, 1, 6.308844901202365e-11));
        await CheckLift(ordered[1].Lower, new(10, .1819630524121432, -.9833053684165742));
        await Assert.That(shorter.Interval.Min).IsEqualTo(.781249999995491).Within(1e-12);
        await Assert.That(shorter.Interval.Max).IsEqualTo(1d).Within(1e-12);
        var mid = shorter.Curve.Evaluate(shorter.Interval.Midpoint);
        await Assert.That(mid.X).IsEqualTo(9.999986450080717).Within(1e-8);
        await Assert.That(mid.Y).IsEqualTo(.7763531874472057).Within(1e-8);
        await Assert.That(mid.Z).IsEqualTo(-.6302981264107991).Within(1e-8);

        static async Task CheckLift(Point3d actual, Point3d expected) =>
            await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-9);
    }
}
