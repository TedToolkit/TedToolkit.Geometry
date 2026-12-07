// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class EntryRiseTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Down = new(0, 0, -1);
    private static readonly Vector3d Tilt = new(.6, 0, .8);
    private static readonly Bounds3d Box = new(new(-1, -2, -3), new(2, 3, .5));
    private static readonly AnalyticSurfaceDefinition.Plane Plane = new(default, Tilt);
    private static readonly AnalyticSurfaceDefinition.Cylinder Cylinder = new(default, Z, 5);
    private static readonly AnalyticSurfaceDefinition.Sphere Sphere = new(default, 5);
    private static readonly AnalyticSurfaceDefinition.Cone Cone = new(default, Z, Math.PI / 4);
    private static readonly AnalyticSurfaceDefinition.Torus Torus = new(default, Z, 10, 2);

    [Test]
    [Arguments("rise-plane")]
    [Arguments("rise-plane-capped")]
    [Arguments("rise-offset")]
    [Arguments("rise-wrong-facing")]
    [Arguments("rise-cylinder")]
    [Arguments("rise-cylinder-inner")]
    [Arguments("rise-cylinder-zero")]
    [Arguments("rise-sphere")]
    [Arguments("rise-sphere-inner")]
    [Arguments("rise-cone")]
    [Arguments("rise-cone-capped")]
    [Arguments("rise-torus")]
    [Arguments("rise-torus-inner")]
    public async Task Should_match_the_positive_and_capped_rise_of_analytic_supports(string key)
    {
        var c = new Point3d(5, 0, 0);
        var s = new Point3d(0, 0, 5);
        var k = new Point3d(4, 0, 4);
        var h = Math.Sqrt(.5);
        Vector3d coneNormal = new(h, 0, -h);
        BoundingCase input = key switch
        {
            "rise-plane" => new(Plane, Tilt, default, default, Z, 2),
            "rise-plane-capped" => new(Plane, Tilt, default, default, Z, 2, Box),
            "rise-offset" => new(Plane, Tilt, new(.8, 0, -.6), default, Z, 2),
            "rise-wrong-facing" => new(Plane, Down, default, default, Z, 2),
            "rise-cylinder" => new(Cylinder, X, c, c, new(.8, 0, .6), 1),
            "rise-cylinder-inner" => new(Cylinder, new(-1, 0, 0), c, c, new(-.8, 0, .6), 1),
            "rise-cylinder-zero" => new(Cylinder, X, c, c, new(.8, 0, .6), 0),
            "rise-sphere" => new(Sphere, Z, s, s, Tilt, 1),
            "rise-sphere-inner" => new(Sphere, Down, s, s, new(.6, 0, -.8), 1),
            "rise-cone" => new(Cone, coneNormal, k, k, X, 1),
            "rise-cone-capped" => new(Cone, coneNormal, k, k, X, 1, new(new(3, -1, 3), new(4.5, 1, 5))),
            "rise-torus" => new(Torus, X, new(12, 0, 0), new(12, 0, 0), new(.5, 0, Math.Sqrt(.75)), 1),
            "rise-torus-inner" => new(Torus, new(-1, 0, 0), new(8, 0, 0), new(8, 0, 0), new(-.8, 0, .6), .8),
            _ => throw new InvalidOperationException("Unknown analytic rise case."),
        };
        var value = EntryRiseOperations.GetAnalyticRise(input.Surface, input.FaceNormal, input.Position, input.Foot,
            input.Axis, input.Reach, input.Bounds, .01);
        await Compare(key, [value]);
        if (key == "rise-torus")
        {
            await Assert.That(value).IsGreaterThan(0);
            await Assert.That(value).IsLessThan(2);
        }
    }

    [Test]
    public async Task Should_match_the_nearest_analytic_support_and_normal_degeneracies()
    {
        foreach (var (key, surface, point) in new (string, AnalyticSurfaceDefinition, Point3d)[]
        {
            ("normal-plane", Plane, new(4, 0, 0)),
            ("normal-cylinder", Cylinder, new(3, 4, 9)),
            ("normal-cylinder-axis", Cylinder, new(0, 0, 9)),
            ("normal-sphere", Sphere, new(0, 3, 4)),
            ("normal-cone", Cone, new(4, 0, 4)),
            ("normal-cone-apex", Cone, default),
            ("normal-torus", Torus, new(10, 0, 2)),
            ("normal-torus-axis", Torus, new(0, 0, 7)),
        })
        {
            var distance = EntryRiseQueries.GetNearestDistance(surface, point);
            var normal = EntryRiseQueries.GetSurfaceNormal(surface, point);
            await Compare(key, normal is { } n ? [distance, n.X, n.Y, n.Z] : [distance]);
        }
        await Compare("cone-backward", [EntryRiseQueries.GetNearestDistance(Cone, new(3, 0, -5))]);
    }

    [Test]
    public async Task Should_match_the_plane_frame_bounds_and_offset_conventions()
    {
        await Compare("plane-oblique", Optional(EntryRiseQueries.GetPlanarRise(Tilt, Z, 2)));
        await Compare("plane-grazing", Optional(EntryRiseQueries.GetPlanarRise(new(1, 0, .1), Z, 2)));
        await Compare("plane-accepted", Optional(EntryRiseQueries.GetPlanarRiseAt(Plane, new(.8, 0, -.6), Z, 2, 1e-6)));
        await Compare("plane-refused", Optional(EntryRiseQueries.GetPlanarRiseAt(Plane, new(0, 0, .1), Z, 2, 1e-6)));
        await Compare("box-rise", [EntryRiseQueries.GetMaximumBoxRise(Box, default, Z, .25),
            Flag(double.IsPositiveInfinity(EntryRiseQueries.GetMaximumBoxRise(null, default, Z, .25)))]);
        await Compare("box-below", [Flag(EntryRiseQueries.AreBoxCornersBelow(Box, default, Z, .5))]);
        await Compare("box-above", [Flag(EntryRiseQueries.AreBoxCornersBelow(Box, default, Z, .49))]);
        await Compare("box-contains", [Flag(EntryRiseQueries.MayBoxContain(Box, new(2.1, 0, 0), .2))]);
        await Compare("box-misses", [Flag(EntryRiseQueries.MayBoxContain(Box, new(2.1, 0, 0), .05))]);
        await Compare("box-invalid", [Flag(EntryRiseQueries.MayBoxContain(Bounds3d.Empty, new(100, 0, 0), 0))]);
        var (a, b) = EntryRiseQueries.GetEffectiveReach(new(2, -3, 1), new(1, 1, 3), Z, 2);
        var (c, d) = EntryRiseQueries.GetEffectiveReach(default, new(1e-12, 0, 0), Z, 2);
        await Compare("foot-reach", [a, b, c, d]);
        await Compare("prism-height", [EntryRiseQueries.LimitPrismHeight(5, new(0, 0, 2), default, Z, -1),
            EntryRiseQueries.LimitPrismHeight(5, new(0, 0, 2), default, Z, 1)]);
        var point = EntryRiseQueries.OffsetPoint(new(1, 2, 3), new(2, -1, 4), .5);
        await Assert.That(EntryRiseQueries.TryGetUnitDirection(new(0, 3, 4), out var direction)).IsTrue();
        await Compare("point-direction", [point.X, point.Y, point.Z, direction.X, direction.Y, direction.Z,
            Flag(!EntryRiseQueries.TryGetUnitDirection(new(1e-9, 0, 0), out _)), Flag(Z.Dot(Z) >= 1), Flag(Z.Dot(Z) > 1)]);
        var matrix = new double[16];
        EntryRiseQueries.CreateWorldToHole(new(1, 2, 3), Down, X).CopyRowVectorMatrixTo(matrix);
        await Compare("frame", matrix);
        var ring = EntryRiseQueries.SampleRing(new(1, 2, 3), Z, 4, .5, 4);
        await Compare("ring", ring.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray());
        await Assert.That(ring.All(p => Math.Abs(p.OffsetFrom(new(1, 2, 3)).LengthSquared - 4) < 1e-12)).IsTrue();
    }

    [Test]
    [Arguments("spline-slope")]
    [Arguments("spline-trim")]
    [Arguments("spline-narrow")]
    public async Task Should_refine_spline_peaks_and_verify_the_trim_before_reporting_the_rise(string key)
    {
        var narrow = key == "spline-narrow";
        var surface = Surface(narrow);
        var sheet = key == "spline-trim" ? Trimmed(surface) : BrepPrimitives.CreateSurfaceSheet(surface);
        var foot = narrow ? surface.Evaluate(.5, .5) : default;
        var reach = narrow ? 15 : 1;
        var portable = BrepConverter.ToRecordWithRadialUses(sheet);
        var value = EntryRiseOperations.GetSplineRise(portable, new(0), foot, Z, Z, reach, 1e-5);
        await Compare(key, Optional(value), narrow ? 2e-4 : 2e-6);
        if (narrow)
            await Assert.That(value.GetValueOrDefault()).IsGreaterThan(1);
        await Assert.That(sheet.GetSplineEntryRise(new(0), foot, Z, Z, reach, 1e-5, new(0, 0, 0, 1))).IsNull();
    }

    [Test]
    public async Task Should_allow_uncertified_homogeneous_hulls_and_reject_clear_cartesian_exclusions()
    {
        var surface = Surface(false);
        var portable = SurfaceConverter.ToRecord(surface);
        await Compare("hull-inside", [Flag(EntryRiseOperations.MaySplineHullContain(portable, new(0, 0, .55), .1))]);
        await Compare("hull-outside", [Flag(EntryRiseOperations.MaySplineHullContain(portable, new(0, 0, .55), .01))]);
        var homogeneous = new HomogeneousBSplineSurface(1, 1,
            [new(default, 1), new(new(0, 1, 0), 1), new(new(1, 0, 0), 1), new(default, -1)], [0, 0, 1, 1], [0, 0, 1, 1]);
        await Compare("hull-weight", [Flag(EntryRiseQueries.MaySplineHullContain(homogeneous, new(200, 0, 0), 0))]);
    }

    [Test]
    [Arguments("ray-top")]
    [Arguments("ray-back")]
    [Arguments("ray-miss")]
    [Arguments("ray-edge")]
    public async Task Should_filter_ray_hits_by_face_identity_positive_distance_and_sense(string key)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 3);
        var top = Enumerable.Range(0, body.Faces.Length).Single(i => body.GetFace(new(i)).Surface.ControlPoints.ToArray().All(p => p.Z == 3));
        var (foot, normal) = key switch
        {
            "ray-back" => (new Point3d(2, 2, 4), Down),
            "ray-miss" => (new Point3d(8, 8, 1), Z),
            "ray-edge" => (new Point3d(4.25, 2, 1), Z),
            _ => (new Point3d(2, 2, 1), Z),
        };
        await Compare(key, [EntryRiseOperations.GetRayScannedRise(BrepConverter.ToRecord(body), new(top), foot, normal, .5)]);
        await Assert.That(() => body.GetRayScannedEntryRise(new(top), foot, normal, .5, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("reentry-gap")]
    [Arguments("reentry-top")]
    [Arguments("reentry-down")]
    [Arguments("reentry-one")]
    [Arguments("reentry-offside")]
    [Arguments("reentry-small")]
    [Arguments("reentry-invalid")]
    public async Task Should_find_the_earliest_air_to_material_transition_on_the_sampled_column(string key)
    {
        var baseBox = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, key == "reentry-one" ? 3 : 1);
        var shifted = key is "reentry-offside" or "reentry-small";
        var secondary = shifted ? BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2.3, 1.7, 2)), .7, .6, 2)
            : BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, 0, 3)), 4, 4, 2);
        var body = key == "reentry-one" ? baseBox : Brep.Boolean(baseBox, secondary, BrepBooleanOperation.Union);
        var origin = new Point3d(2, 2, key == "reentry-down" ? 5 : 0);
        var axis = key == "reentry-down" ? Down : Z;
        var reach = key switch { "reentry-small" => .2, "reentry-offside" => .8, "reentry-invalid" => 0, _ => .5 };
        var top = key == "reentry-top" ? 2.9 : 6;
        var value = EntryRiseOperations.GetColumnReentry(BrepConverter.ToRecord(body), origin, axis, reach, top, 1e-6);
        await Compare(key, Optional(value), 2e-8);
        await Assert.That(() => body.GetEntryColumnReentry(origin, axis, reach, top, 1e-6, new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineSurface Surface(bool narrow)
    {
        var count = narrow ? 17 : 2;
        var cols = narrow ? 4 : 2;
        var degree = narrow ? 3 : 1;
        var size = narrow ? 10d : 1d;
        Point3d[] points = new Point3d[count * cols];
        for (var i = 0; i < count; i++)
            for (var j = 0; j < cols; j++)
            {
                var x = -size + 2 * size * i / (count - 1);
                var y = -size + 2 * size * j / (cols - 1);
                var z = narrow ? i == 9 && (j == 1 || j == 2) ? 4 : 0 : .5 * x;
                points[i * cols + j] = new(x, y, z);
            }
        var u = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Range(1, count - degree - 1)
            .Select(i => i / (double)(count - degree))).Concat(Enumerable.Repeat(1d, degree + 1)).ToArray();
        var v = Enumerable.Repeat(0d, cols).Concat(Enumerable.Repeat(1d, cols)).ToArray();
        return new(degree, cols - 1, points, u, v);
    }

    private static Brep Trimmed(BSplineSurface surface)
    {
        ImmutableArray<ICurve3d> edges =
        [
            new LineSegment3d(surface.Evaluate(.25, .25), surface.Evaluate(.75, .25)),
            new LineSegment3d(surface.Evaluate(.75, .25), surface.Evaluate(.75, .75)),
            new LineSegment3d(surface.Evaluate(.75, .75), surface.Evaluate(.25, .75)),
            new LineSegment3d(surface.Evaluate(.25, .75), surface.Evaluate(.25, .25)),
        ];
        return BrepPrimitives.CreateTrimmedSurfaceSheet(surface, [edges], 1e-6);
    }

    private static double[] Optional(double? value) => value is { } v ? [1, v] : [0];
    private static double Flag(bool value) => value ? 1 : 0;

    private static async Task Compare(string key, double[] actual, double tolerance = 1e-8)
    {
        var native = await SolidCoreReference.ReadObservations("entry_rise", "TEDTOOLKIT_ENTRY_RISE_REFERENCE");
        var expected = native[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{key}, value {i}");
    }

    private readonly record struct BoundingCase(AnalyticSurfaceDefinition Surface, Vector3d FaceNormal, Point3d Position, Point3d Foot,
        Vector3d Axis, double Reach, Bounds3d? Bounds = null);
}
