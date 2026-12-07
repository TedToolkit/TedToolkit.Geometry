// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays sweep/skin_ends.rs and the loft_with_ends Ops cases.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LoftEndTangentTests
{
    [Test]
    public async Task Should_set_a_separate_speed_for_each_compatible_end_control()
    {
        var first = new BSplineCurve(1, [new(0, 0, 0), new(10, 0, 0)], [0, 0, 1, 1]);
        var second = new BSplineCurve(1, [new(0, 0, 2), new(13, 0, 2)], [0, 0, 1, 1]);
        var (surface, sites) = BSplineSurface.CreateLoftWithEndTangents([first, second],
            new(new(0, 0, 2), 1.2), new(new(0, 0, 1), .6));
        await Assert.That(surface.DegreeU).IsEqualTo(3);
        await Assert.That(sites.SequenceEqual([0d, 1d])).IsTrue();
        foreach (var v in new[] { 0d, .25, .65, 1d })
        {
            var p = first.Evaluate(v);
            var q = second.Evaluate(v);
            var speed = double.Lerp(2, Math.Sqrt(13), v);
            var start = new Vector3d(0, 0, 1.2 * speed);
            var end = new Vector3d(0, 0, .6 * speed);
            await Assert.That(surface.EvaluateWithDerivatives(0, v).DerivativeU.Subtract(start).Length).IsEqualTo(0d).Within(1e-11);
            await Assert.That(surface.EvaluateWithDerivatives(1, v).DerivativeU.Subtract(end).Length).IsEqualTo(0d).Within(1e-11);
            foreach (var u in new[] { .15, .5, .9 })
            {
                var from = 1 - u;
                var a = p.Along(start, 1d / 3);
                var b = q.Along(end, -1d / 3);
                var expected = p.OffsetFrom(default).Scale(from * from * from).Add(a.OffsetFrom(default).Scale(3 * from * from * u))
                    .Add(b.OffsetFrom(default).Scale(3 * from * u * u)).Add(q.OffsetFrom(default).Scale(u * u * u)).AsPoint();
                await Assert.That(surface.Evaluate(u, v).OffsetFrom(expected).Length).IsEqualTo(0d).Within(1e-11);
            }
        }
    }

    [Test]
    public async Task Should_keep_a_rational_end_tangent_in_the_requested_direction_at_nonuniform_sites()
    {
        BSplineCurve[] rings = [Arc(2, 0), Arc(3, 4), Arc(5, 9)];
        var z = new Vector3d(0, 0, 1);
        var (uSurface, _) = BSplineSurface.CreateLoftWithEndTangents(rings, new(z, 1.2), new(z, .6), [0, .25, 1]);
        var (vSurface, _) = BSplineSurface.CreateLoftWithEndTangents(rings, new(z, 1.2), new(z, .6), [0, .25, 1], SurfaceParameterAxis.V);
        var firstSpeed = new BSplineCurve(2, [new(0, 0, 1.2 * Math.Sqrt(17) / .25), new(0, 0, 1.2 * Math.Sqrt(18) / .25),
            new(0, 0, 1.2 * Math.Sqrt(17) / .25)], rings[0].Knots, rings[0].Weights);
        foreach (var v in new[] { 0d, .2, .5, .83, 1d })
        {
            await Assert.That(uSurface.Evaluate(.25, v).OffsetFrom(rings[1].Evaluate(v)).Length).IsEqualTo(0d).Within(1e-10);
            var speed = firstSpeed.Evaluate(v).OffsetFrom(default);
            await Assert.That(uSurface.EvaluateWithDerivatives(0, v).DerivativeU.Subtract(speed).Length).IsEqualTo(0d).Within(1e-10);
            await Assert.That(vSurface.EvaluateWithDerivatives(v, 0).DerivativeV.Subtract(speed).Length).IsEqualTo(0d).Within(1e-10);
            await Assert.That(uSurface.EvaluateWithDerivatives(1, v).DerivativeU.Cross(z).Length).IsEqualTo(0d).Within(1e-10);
        }

        static BSplineCurve Arc(double r, double z) => new(2, [new(r, 0, z), new(r, r, z), new(0, r, z)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
    }

    [Test]
    [Arguments("skin-stacked", 1d, 1d)]
    [Arguments("skin-shifted", 1.2, .6)]
    [Arguments("skin-start", .8, 0d)]
    [Arguments("skin-end", 0d, .8)]
    public async Task Should_match_the_solid_and_centroid_for_square_end_conditions(string key, double first, double last)
    {
        var expected = (await ReadNative())[key];
        var stacked = key == "skin-stacked";
        ImmutableArray<CurveRecord>[] sections = [Records(Square(0, 0, 10, 0)), Records(Square(stacked ? 0 : 6, 0, 10, stacked ? 7 : 8))];
        var record = BrepOperations.LoftWithSquareEnds(sections, first == 0 ? null : first, last == 0 ? null : last);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await CompareBody(body, expected);
        if (!stacked)
        {
            var curved = body.Faces.ToArray().First(face => face.Plane is null);
            await Assert.That(curved.Surface.DegreeU).IsEqualTo(first == 0 || last == 0 ? 2 : 3);
        }
    }

    [Test]
    public async Task Should_build_uncapped_walls_and_keep_inner_loops_in_capped_regions()
    {
        var native = await ReadNative();
        var sheet = BrepPrimitives.CreateLoftWithSquareEnds([Square(0, 0, 10, 0), Square(6, 0, 10, 8)], 1.2, .6, capEnds: false);
        await Assert.That(sheet.IsOrientedSheet).IsTrue();
        await Assert.That(sheet.GetSurfaceArea(1e-8)).IsEqualTo(native["skin-sheet"][0]).Within(1e-6);
        var solid = BrepPrimitives.CreateLoftWithSquareEnds([Frame(0), Frame(7)], 1, 1);
        await CompareBody(solid, native["skin-hollow"]);
        var voidPoint = solid.ClassifyPoint(new(5, 5, 4));
        var exterior = solid.ClassifyPoint(new(15, 15, 4));
        await Assert.That(voidPoint.Location).IsEqualTo(BrepPointLocation.Region);
        await Assert.That(voidPoint.Region).IsEqualTo(exterior.Region);
        await Assert.That(solid.Faces.ToArray().Count(face => face.Loops.Length == 2)).IsEqualTo(2);

        static ImmutableArray<ICurve3d> Frame(double z) => [.. Square(0, 0, 10, z), .. Loop(
            [new(3, 3, z), new(3, 7, z), new(7, 7, z), new(7, 3, z)])];
    }

    [Test]
    public async Task Should_skin_three_rational_rings_with_a_shared_periodic_seam()
    {
        var expected = (await ReadNative())["skin-cylinder"];
        var body = BrepPrimitives.CreateLoftWithSquareEnds([Ring(0), Ring(5), Ring(12)], 1, 1);
        await CompareBody(body, expected);
        await Assert.That(body.Faces[0].Surface.Weights.IsEmpty).IsFalse();

        static ImmutableArray<ICurve3d> Ring(double z) => [new Circle3d(Frame3d.Identity.Translate(new(0, 0, z)), 5)];
    }

    [Test]
    public async Task Should_refuse_nonfinite_conditions_and_coplanar_neighbors_of_a_square_end()
    {
        var expected = (await ReadNative())["skin-refusals"];
        await Assert.That(expected.All(refusal => refusal == 1d)).IsTrue();
        ImmutableArray<ICurve3d>[] stacked = [Square(0, 0, 10, 0), Square(0, 0, 10, 7)];
        await Assert.That(() => BrepPrimitives.CreateLoftWithSquareEnds(stacked)).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateLoftWithSquareEnds(stacked, 0)).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateLoftWithSquareEnds(stacked, endWeight: double.PositiveInfinity)).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateLoftWithSquareEnds([stacked[0], Square(20, 0, 10, 0)], 1))
            .Throws<ArgumentException>();
    }

    private static ImmutableArray<ICurve3d> Square(double x, double y, double d, double z) =>
        Loop([new(x, y, z), new(x + d, y, z), new(x + d, y + d, z), new(x, y + d, z)]);

    private static ImmutableArray<ICurve3d> Loop(Point3d[] points) => [.. Enumerable.Range(0, points.Length)
        .Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % points.Length]))];

    private static ImmutableArray<CurveRecord> Records(ImmutableArray<ICurve3d> input) => [.. input.Select(CurveConverter.ToRecord)];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");

    internal static async Task CompareBody(Brep body, double[] expected, double tolerance = 1e-6)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.TryGetMassProperties(1, default, out var measured, 1e-8)).IsTrue();
        double[] actual = [measured.Volume, measured.SurfaceArea, measured.Centroid.X, measured.Centroid.Y,
            measured.Centroid.Z, body.Faces.Length];
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance);
    }
}
