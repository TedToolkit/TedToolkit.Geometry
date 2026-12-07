// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises SolidCore SurfaceProjectedIntersect on planar and bilinear supports.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceNormalCrossingParityTests
{
    /// <summary>Compares reported parameters, both spatial witnesses and the oriented depth with the pinned solver.</summary>
    [Test]
    [Arguments("plane-above")]
    [Arguments("plane-below")]
    [Arguments("plane-two")]
    [Arguments("trace-window")]
    [Arguments("plane-miss")]
    [Arguments("both-endpoints")]
    [Arguments("saddle-above")]
    [Arguments("saddle-below")]
    [Arguments("projected-overlap")]
    [Arguments("cylinder-ruling-overlap")]
    [Arguments("cone-ruling-overlap")]
    [Arguments("cone-ruling-swapped")]
    [Arguments("ruling-transverse")]
    [Arguments("ruling-miss")]
    public async Task Should_find_the_native_surface_normal_crossings(string scenario)
    {
        var native = await SolidCoreReference.ReadObservations("surface_normal_crossings",
            "TEDTOOLKIT_SURFACE_NORMAL_CROSSINGS_REFERENCE");
        var expected = native[scenario];
        var (trace, source) = scenario.Contains("ruling", StringComparison.Ordinal)
            ? CreateRulingCurves(scenario)
            : CreateCurves(scenario);
        ParameterInterval? window = scenario == "trace-window" ? new(.5, 1) : null;
        var crossings = trace.IntersectAlongSurfaceNormals(source, traceInterval: window);
        await Assert.That(crossings.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < crossings.Length; i++)
        {
            var start = 1 + 13 * i;
            await Assert.That(expected[start]).IsEqualTo(1d);
            await Check(crossings[i], expected[(start + 1)..(start + 11)]);
            if (scenario.EndsWith("-overlap", StringComparison.Ordinal) || scenario == "cone-ruling-swapped")
                continue;
            var t = expected[start + 1];
            var s = expected[start + 2];
            var found = trace.TryIntersectAlongSurfaceNormal(source, t * .98, Math.Max(window?.Min ?? 0, s * .98),
                out var local, traceInterval: window);
            await Assert.That(found).IsTrue();
            await Check(local, expected[(start + 1)..(start + 11)]);
        }
    }

    /// <summary>Checks the clipped affine overlap and a correspondence that runs in reverse.</summary>
    [Test]
    public async Task Should_pair_the_midpoints_of_a_clipped_reversed_projection()
    {
        var (trace, _) = CreateCurves("projected-overlap");
        var reversed = Segment(new(1, .4, 2), new(0, .4, 2));
        var contacts = trace.IntersectAlongSurfaceNormals(reversed, spatialInterval: new(.15, .65),
            traceInterval: new(.6, .95));
        await Assert.That(contacts.Length).IsEqualTo(1);
        var hit = contacts[0];
        await Assert.That(hit.Witness.FirstParameter).IsEqualTo(.275).Within(1e-10);
        await Assert.That(hit.Witness.SecondParameter).IsEqualTo(.725).Within(1e-10);
        await Assert.That(hit.SignedNormalDistance).IsEqualTo(2d).Within(1e-10);
    }

    private static async Task Check(SurfaceProjectedCrossing crossing, double[] expected)
    {
        var witness = crossing.Witness;
        double[] observed =
        [
            witness.FirstParameter, witness.SecondParameter, witness.FirstPoint.X, witness.FirstPoint.Y, witness.FirstPoint.Z,
            witness.SecondPoint.X, witness.SecondPoint.Y, witness.SecondPoint.Z,
            crossing.SignedNormalDistance, crossing.TangentialResidual,
        ];
        for (var i = 0; i < observed.Length; i++)
            await Assert.That(observed[i]).IsEqualTo(expected[i]).Within(1e-9);
    }

    private static (CurveOnSurface Trace, BSplineCurve Source) CreateCurves(string scenario)
    {
        var saddle = scenario is "saddle-above" or "saddle-below";
        ReadOnlySpan<double> knots = [0, 0, 1, 1];
        var v = saddle ? .25 : .4;
        var support = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, saddle ? 1 : 0)],
            knots, knots);
        var trace = new CurveOnSurface(support, Segment(new(0, v, 0), new(1, v, 0)));
        var source = scenario switch
        {
            "plane-above" => Segment(new(.3, 0, 2), new(.3, 1, 2)),
            "plane-below" => Segment(new(.72, 0, -3), new(.72, 1, -3)),
            "plane-two" or "trace-window" => new BSplineCurve(2,
                [new(0, .55, 1), new(.5, .15, 1), new(1, .55, 1)], [0, 0, 0, 1, 1, 1]),
            "both-endpoints" => Segment(new(1, 0, 1), new(1, .4, 1)),
            "plane-miss" => Segment(new(.3, .7, 1), new(.6, .8, 1)),
            "projected-overlap" => Segment(new(0, .4, 2), new(1, .4, 2)),
            _ => SaddleSegment(v, scenario == "saddle-above" ? .5 : -.5),
        };
        return (trace, source);
    }

    private static BSplineCurve SaddleSegment(double v, double depth)
    {
        const double u = .65;
        var p = new Point3d(u, v, u * v).Along(new(-v, -u, 1), depth);
        return Segment(p.Along(new(0, 1, 0), -.4), p.Along(new(0, 1, 0), .6));
    }

    private static (CurveOnSurface Trace, BSplineCurve Source) CreateRulingCurves(string scenario)
    {
        var radius = scenario is "cylinder-ruling-overlap" or "ruling-miss" ? 3 : 4;
        var q = Math.Sqrt(.5);
        var support = new BSplineSurface(2, 1,
            [new(3, 0, 0), new(radius, 0, 6), new(3, 3, 0), new(radius, radius, 6), new(0, 3, 0), new(0, radius, 6)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, q, q, 1, 1]);
        var swapped = scenario == "cone-ruling-swapped";
        var trace = swapped ? new CurveOnSurface(support.SwapUV(), Segment(new(0, .5, 0), new(1, .5, 0)))
            : new CurveOnSurface(support, Segment(new(.5, 0, 0), new(.5, 1, 0)));
        var slope = (radius - 3) / 6d;
        var tangent = new Vector3d(-q, q, 0);
        var normal = new Vector3d(q, q, -slope);
        normal = normal.Divide(normal.Length);
        var depth = scenario switch
        {
            "cylinder-ruling-overlap" => .75,
            "ruling-miss" => .5,
            "ruling-transverse" => 1,
            _ => -.5,
        };
        var source = scenario switch
        {
            "ruling-transverse" => Segment(Point(.65).Along(tangent, -.35), Point(.65).Along(tangent, .65)),
            "ruling-miss" => Segment(Point(0).Along(tangent, 2), Point(1).Along(tangent, 2)),
            _ => Segment(Point(0), Point(1)),
        };
        return (trace, source);

        Point3d Point(double t)
        {
            var r = q * (3 + 6 * slope * t);
            return new Point3d(r, r, 6 * t).Along(normal, depth);
        }
    }

    private static BSplineCurve Segment(Point3d start, Point3d end) => new(1, [start, end], [0, 0, 1, 1]);
}
