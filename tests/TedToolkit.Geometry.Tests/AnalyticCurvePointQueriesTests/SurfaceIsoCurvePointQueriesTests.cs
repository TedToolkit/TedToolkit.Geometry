// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.AnalyticCurvePointQueriesTests;

internal sealed class SurfaceIsoCurvePointQueriesTests
{
    private const double Tolerance = 1e-11;

    /// <summary>Verifies point queries on the archived polynomial section in its original varying coordinate.</summary>
    [Test]
    public async Task Should_project_onto_the_native_archived_isocurve()
    {
        var reference = await SolidCoreReference.ReadObservations("legacy_surface", "TEDTOOLKIT_LEGACY_SURFACE_REFERENCE");
        var row = reference["iso-surface-be"];
        var bytes = Array.ConvertAll(reference["data-iso-surface-be"], value => checked((byte)value));
        var (curve, consumed) = LegacyCurveReader.Read(bytes, checked((ulong)row[1]), (LegacyDatabaseEncoding)row[0]);
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        var iso = (SurfaceIsoCurve3d)curve;

        // The captured varying tangent has zero X component and the section is affine.
        var parameter = row[15];
        var foot = new Point3d(row[16], row[17], row[18]);
        var target = new Point3d(foot.X + 1, foot.Y, foot.Z);
        await AssertFoot(iso, iso.SolvePoint(target).Single(), parameter, foot, 1);
        await AssertFoot(iso, iso.SolvePoint(target, new(CurvePointQuery.Normal)).Single(), parameter, foot, 1);
        var dropped = iso.DropPoint(target);
        await AssertFoot(iso, dropped.Solution!.Value, parameter, foot, 1);
        await Assert.That(dropped.Projection).IsEqualTo(dropped.Solution);

        var clipped = new ParameterInterval(-1, row[4]);
        var clippedFoot = new Point3d(foot.X, foot.Y + .5 * row[20], foot.Z + .5 * row[21]);
        var clippedDistance = double.Hypot(1, .5 * double.Hypot(row[20], row[21]));
        await AssertFoot(iso, iso.SolvePoint(target, interval: clipped).Single(), clipped.Min, clippedFoot, clippedDistance);
        await Assert.That(iso.SolvePoint(target, new(CurvePointQuery.Normal), clipped).Length).IsEqualTo(0);
    }

    /// <summary>Verifies interior and clipped endpoint solutions on independent sections in both axis orders.</summary>
    [Test]
    public async Task Should_keep_the_source_parameter_point_and_side_on_affine_isocurves()
    {
        var surface = AffineSurface();
        var fixedU = new SurfaceIsoCurve3d(surface, SurfaceParameterAxis.U, .5);
        var target = new Point3d(5.5, 6, 8.75);
        var foot = new Point3d(3.5, 6, 8.75);
        await AssertFoot(fixedU, fixedU.SolvePoint(target).Single(), 1, foot, 2);
        await AssertFoot(fixedU, fixedU.SolvePoint(target, new(CurvePointQuery.Normal)).Single(), 1, foot, 2);
        await AssertFoot(fixedU, fixedU.DropPoint(target, new(CurvePointQuery.Normal)).Solution!.Value, 1, foot, 2);
        await Assert.That(fixedU.SolvePoint(target, new(DistanceLimit: 1)).Length).IsEqualTo(0);

        var clipped = new ParameterInterval(-1, 0);
        var end = new Point3d(3.5, 4.5, 6.75);
        await AssertFoot(fixedU, fixedU.SolvePoint(target, interval: clipped).Single(), 0, end,
            double.Hypot(2, 2.5), SplineKnotSide.Left);
        await Assert.That(fixedU.SolvePoint(target, new(CurvePointQuery.Normal), clipped).Length).IsEqualTo(0);

        var endpointTarget = new Point3d(5.5, 4.5, 6.75);
        await AssertFoot(fixedU, fixedU.SolvePoint(endpointTarget, new(CurvePointQuery.Normal), clipped).Single(),
            0, end, 2, SplineKnotSide.Left);
        await AssertFoot(fixedU, fixedU.SolvePoint(target, new(CurvePointQuery.Normal), new(1, 1)).Single(),
            1, foot, 2);

        var fixedV = new SurfaceIsoCurve3d(surface, SurfaceParameterAxis.V, -1, SplineKnotSide.Left);
        await AssertFoot(fixedV, fixedV.SolvePoint(new(5, 5, 5.5)).Single(), 1, new(5, 3, 5.5), 2);
    }

    /// <summary>Preserves exact stationarity at a clipped endpoint when the displacement components cancel.</summary>
    [Test]
    public async Task Should_find_a_normal_at_the_exact_clipped_upper_endpoint()
    {
        var iso = LinearSection(0, 2, default, new(2, 2, 0));
        var normal = iso.SolvePoint(new(14, -12, 0), new(CurvePointQuery.Normal), new(0, 1)).Single();
        await AssertFoot(iso, normal, 1, new(1, 1, 0), double.Hypot(13, 13), SplineKnotSide.Left);
        await Assert.That(normal.Parameters.Min).IsEqualTo(1);
    }

    /// <summary>Preserves an axial projection separated by a much larger perpendicular displacement.</summary>
    [Test]
    public async Task Should_preserve_the_tiny_tangential_component_of_a_large_displacement()
    {
        var speed = Math.ScaleB(1, -600);
        var separation = Math.ScaleB(1, 900);
        var iso = LinearSection(0, 2, default, new(2 * speed, 0, 0));
        var target = new Point3d(speed, separation, 0);
        var closest = iso.SolvePoint(target).Single();
        await Assert.That(closest.Parameters.Min).IsEqualTo(1);
        await Assert.That(closest.Point).IsEqualTo(new Point3d(speed, 0, 0));
        await Assert.That(closest.Distance).IsEqualTo(separation);
        await Assert.That(iso.SolvePoint(target, new(CurvePointQuery.Normal)).Single()).IsEqualTo(closest);
    }

    /// <summary>Preserves the parameter close to the upper end of a wide affine interval.</summary>
    [Test]
    public async Task Should_project_from_the_nearer_endpoint_of_a_wide_interval()
    {
        var lower = -Math.ScaleB(1, 55);
        var iso = LinearSection(lower, 0, new(lower, 0, 0), default);
        var target = new Point3d(-1, 0, 0);
        var closest = iso.SolvePoint(target).Single();
        await AssertFoot(iso, closest, -1, target, 0);
        await Assert.That(closest.Parameters.Min).IsEqualTo(-1);
        await Assert.That(iso.SolvePoint(target, new(CurvePointQuery.Normal)).Single()).IsEqualTo(closest);
    }

    /// <summary>Verifies refusal when varying knots, degree, weights, or a zero tangent prevent the affine solve.</summary>
    [Test]
    public async Task Should_refuse_isocurves_outside_the_regular_single_polynomial_span()
    {
        var rational = AffineSurface([1, 2, 1, 2]);
        var bent = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 1), new(0, 2, 0), new(1, 0, 0), new(1, 1, 1), new(1, 2, 0)],
            [0, 0, 1, 1], [0, 0, 1, 2, 2]);
        var quadratic = new BSplineSurface(1, 2, bent.ControlPoints, [0, 0, 1, 1], [0, 0, 0, 2, 2, 2]);
        var constant = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 0, 0), new(1, 0, 0), new(1, 0, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        foreach (var surface in new[] { rational, bent, quadratic, constant })
        {
            var iso = new SurfaceIsoCurve3d(surface, SurfaceParameterAxis.U, .5);
            await Assert.That(() => iso.SolvePoint(default)).Throws<NotSupportedException>();
        }
    }

    private static BSplineSurface AffineSurface(ReadOnlySpan<double> weights = default) => new(1, 1,
        [new(2, 3, 4), new(2, 9, 12), new(8, 3, 7), new(8, 9, 15)],
        [0, 0, 2, 2], [-1, -1, 3, 3], weights);

    private static SurfaceIsoCurve3d LinearSection(double lower, double upper, Point3d first, Point3d last) =>
        new(new BSplineSurface(1, 1, [first, last, new(first.X, first.Y, 1), new(last.X, last.Y, 1)],
            [0, 0, 1, 1], [lower, lower, upper, upper]), SurfaceParameterAxis.U, 0);

    private static async Task AssertFoot(SurfaceIsoCurve3d iso, CurvePointSolution solution, double parameter,
        Point3d expected, double distance, SplineKnotSide side = SplineKnotSide.Right)
    {
        await Assert.That(solution.Parameters.Min).IsEqualTo(parameter).Within(Tolerance);
        await Assert.That(solution.IsRange).IsFalse();
        await Assert.That(solution.Side).IsEqualTo(side);
        await Assert.That(solution.Point).IsEqualTo(iso.EvaluateJet(solution.Parameters.Min, solution.Side).Position);
        await Assert.That(solution.Point.X).IsEqualTo(expected.X).Within(Tolerance);
        await Assert.That(solution.Point.Y).IsEqualTo(expected.Y).Within(Tolerance);
        await Assert.That(solution.Point.Z).IsEqualTo(expected.Z).Within(Tolerance);
        await Assert.That(solution.Distance).IsEqualTo(distance).Within(Tolerance);
    }
}
