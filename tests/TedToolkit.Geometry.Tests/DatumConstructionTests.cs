// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class DatumConstructionTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d MinusX = new(-1, 0, 0);
    private static readonly Vector3d MinusY = new(0, -1, 0);
    private static readonly Vector3d MinusZ = new(0, 0, -1);
    private static readonly Frame3d XY = DatumConstruction.PlaneFromAxes(default, X, Y);

    [Test]
    public async Task Should_match_plane_intersections_and_the_model_reach_rule()
    {
        var first = DatumConstruction.PlaneFromNormal(new(10, 0, 0), new(1, 1, 0));
        var second = DatumConstruction.PlaneFromNormal(new(0, 0, 6), new(0, 1, 1));
        var third = DatumConstruction.PlaneFromNormal(new(8, 0, 0), new(1, 0, 1));
        var z20 = DatumConstruction.PlaneFromNormal(new(0, 0, 20), Z);
        var angle = double.DegreesToRadians(.4);
        var tilted = DatumConstruction.PlaneFromNormal(default, new(0, -Math.Sin(angle), Math.Cos(angle)));
        var sliver = DatumConstruction.PlaneFromNormal(default, new(0, -1e-8, 1));
        var reach = new DatumTolerances(DatumTolerances.Default.Linear, 2000);
        foreach (var (key, a, b, tol) in new (string, Frame3d, Frame3d, DatumTolerances?)[]
        {
            ("planes-slanted", first, second, null),
            ("planes-reversed", second, first, null),
            ("planes-parallel", XY, z20, null),
            ("planes-small-tilt", XY, tilted, null),
            ("planes-shallow-default", XY, sliver, null),
            ("planes-shallow-long-reach", XY, sliver, reach),
        })
            await Compare(key, () => Read(DatumConstruction.IntersectPlanes(a, b, tol)));

        await Compare("three-slanted", () => Read(DatumConstruction.IntersectPlanes(first, second, third)));
        await Compare("three-one-line", () => Read(DatumConstruction.IntersectPlanes(
            DatumConstruction.PlaneFromNormal(default, Y), DatumConstruction.PlaneFromNormal(default, X),
            DatumConstruction.PlaneFromNormal(default, new(1, -1, 0)))));
        await Compare("three-parallel-pair", () => Read(DatumConstruction.IntersectPlanes(XY, first, z20)));
        await Compare("line-crosses", () => Read(DatumConstruction.IntersectLineAndPlane(new(default, Z), z20)));
        await Compare("line-lies-in-plane", () => Read(DatumConstruction.IntersectLineAndPlane(new(default, X), XY)));
        await Compare("line-misses-plane", () => Read(DatumConstruction.IntersectLineAndPlane(new(default, X), z20)));

        var line = DatumConstruction.IntersectPlanes(first, second);
        foreach (var plane in new[] { first, second })
        {
            await Assert.That(line.Origin.GetSignedProjection(plane.Origin, plane.ZAxis)).IsEqualTo(0).Within(1e-12);
            await Assert.That(line.Direction.Dot(plane.ZAxis)).IsEqualTo(0).Within(1e-12);
        }
        var middle = first.Origin.Midpoint(second.Origin);
        await Assert.That(line.Origin.GetSignedProjection(middle, line.Direction)).IsEqualTo(0).Within(1e-12);
    }

    [Test]
    public async Task Should_match_closest_lines_and_planes_constructed_from_lines_or_points()
    {
        Line3d x = new(default, X);
        Line3d y = new(default, Y);
        Line3d parallel = new(new(0, 2, 0), MinusX);
        Line3d skew = new(new(1, 1, 3), Y);
        Line3d nearby = new(new(1, 1, DatumTolerances.Default.Linear), Y);
        foreach (var (key, a, b) in new (string, Line3d, Line3d)[]
        {
            ("closest-skew", x, skew), ("closest-swapped", skew, x), ("closest-meet", x, y), ("closest-parallel", x, parallel),
        })
        {
            await Compare(key, () =>
            {
                var (middle, gap) = DatumConstruction.ClosestLines(a, b);
                return [.. Read(middle), gap];
            });
        }
        foreach (var (key, a, b) in new (string, Line3d, Line3d)[]
        {
            ("frame-crossed-lines", x, y), ("frame-parallel-lines", x, parallel),
            ("frame-skew-lines", x, skew), ("frame-gap-at-zone", x, nearby),
            ("frame-same-line", x, new(new(4, 0, 0), MinusX)),
        })
            await Compare(key, () => Read(DatumConstruction.PlaneThroughLines(a, b)));

        Point3d aPoint = new(2, 3, 1);
        Point3d bPoint = new(6, 3, 1);
        Point3d cPoint = new(2, 7, 2);
        var frame = DatumConstruction.PlaneThroughPoints(aPoint, bPoint, cPoint);
        await Compare("frame-three-points", () => Read(frame));
        await Compare("frame-coincident", () => Read(DatumConstruction.PlaneThroughPoints(default, default, new(0, 1, 0))));
        await Compare("frame-collinear", () => Read(DatumConstruction.PlaneThroughPoints(default, new(1, 0, 0), new(2, 0, 0))));
        await Compare("frame-line-point", () => Read(DatumConstruction.PlaneThroughLineAndPoint(x, new(2, 2, 3))));
        await Compare("frame-on-axis", () => Read(DatumConstruction.PlaneThroughLineAndPoint(x, new(1, 0, 0))));
        foreach (var p in new[] { aPoint, bPoint, cPoint })
            await Assert.That(p.GetSignedProjection(frame.Origin, frame.ZAxis)).IsEqualTo(0).Within(1e-12);
        await Assert.That(frame.XAxis.Dot(X)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_match_derived_planes_and_preserve_the_frame_under_rotation()
    {
        Line3d x = new(default, X);
        Line3d z = new(default, Z);
        await Compare("frame-perpendicular", () => Read(DatumConstruction.PerpendicularPlaneThroughLine(XY, new(new(1, 2, 3), new(1, 1, 0)))));
        await Compare("frame-already-square", () => Read(DatumConstruction.PerpendicularPlaneThroughLine(XY, z)));
        await Compare("frame-square", () => Read(DatumConstruction.PlaneSquareToLine(z, new(1, 2, 3))));
        await Compare("frame-relocate", () => Read(DatumConstruction.MovePlaneThroughPoint(XY, new(1, 2, 3))));
        Point3d pivot = new(0, 2, 0);
        var rotated = DatumConstruction.RotatePlane(XY, new(pivot, X), Math.PI / 6);
        await Compare("frame-rotate", () => Read(rotated));
        await Compare("frame-bad-angle", () => Read(DatumConstruction.RotatePlane(XY, x, double.NaN)));
        await Compare("mid-parallel", () => Read(DatumConstruction.Midplane(XY, DatumConstruction.PlaneFromNormal(new(5, 1, 20), MinusZ))));
        await Compare("mid-coincident", () => Read(DatumConstruction.Midplane(XY, XY)));
        await Compare("mid-intersect", () => Read(DatumConstruction.Midplane(XY, DatumConstruction.PlaneFromNormal(new(0, 2, 0), MinusY))));
        await Assert.That(pivot.GetSignedProjection(rotated.Origin, rotated.ZAxis)).IsEqualTo(0).Within(1e-12);
        await Assert.That(rotated.XAxis.Cross(rotated.YAxis).Dot(rotated.ZAxis)).IsEqualTo(1).Within(1e-12);
    }

    [Test]
    public async Task Should_match_unit_constructors_extents_and_point_selection()
    {
        var model = DatumTolerances.Default;
        var custom = new DatumTolerances(.1, 3);
        await CompareValues("model-default", [model.Linear, model.Reach]);
        await CompareValues("extent-box", [model.GetExtent([default, new(3, 4, 0)])]);
        await CompareValues("extent-empty", [model.GetExtent([])]);
        await CompareValues("extent-scale", [custom.GetExtent([new(1, 0, 0), new(1, 0, 0)])]);
        await CompareValues("tilt-bounds", [Flag(custom.IsTiltWithin(.025, 4)), Flag(custom.IsTiltWithin(-.026, 4)),
            Flag(custom.IsTiltWithin(double.NaN, 4))]);
        await Compare("line-unit-small", () => Read(DatumConstruction.CreateLine(new(1, 0, 0), new(1e-300, 0, 0))));
        await Compare("line-unit-zero", () => Read(DatumConstruction.CreateLine(new(1, 0, 0), default)));
        await Compare("line-from-points", () => Read(DatumConstruction.LineThroughPoints(new(1, 0, 0), new(4, 3, 0))));
        await Compare("line-close-points", () => Read(DatumConstruction.LineThroughPoints(default, new(model.Linear, 0, 0))));
        await Compare("line-nonfinite", () => Read(DatumConstruction.CreateLine(default, new(double.NaN, 0, 0))));
        await Compare("frame-from-axis", () => Read(DatumConstruction.PlaneFromAxes(new(1, 2, 3), new(3, 0, 0), new(4, -2, 1))));
        await Compare("frame-axis-parallel", () => Read(DatumConstruction.PlaneFromAxes(default, X, MinusX)));
        await Compare("frame-from-normal", () => Read(DatumConstruction.PlaneFromNormal(new(1, 0, 0), Y)));
        await Compare("frame-from-reference", () => Read(DatumConstruction.PlaneFromNormalAndXAxis(default, new(0, 0, 2), new(3, 0, 1))));
        await Compare("frame-reference-along", () => Read(DatumConstruction.PlaneFromNormalAndXAxis(default, Z, new(0, 0, 4))));
        await Compare("centroid-two", () => Read(DatumConstruction.Centroid([default, new(2, 4, 6)])));
        await Compare("centroid-one", () => Read(DatumConstruction.Centroid([default])));
        await Compare("nearest-tie", () => Read(DatumConstruction.NearestPoint([new(1, 0, 0), new(-1, 0, 0), new(0, 5, 0)], default)));
        await Compare("nearest-empty", () => Read(DatumConstruction.NearestPoint([], default)));
    }

    [Test]
    public async Task Should_report_datum_failure_kinds_alongside_the_original_curve_reasons()
    {
        // Pinned error/datum.rs::tests::a_datum_failure_reads_back_with_its_kind.
        var circle = new Circle3d(XY, 2);
        var notStraight = await Assert.That(() => DatumCurveQueries.GetLine(circle)).Throws<DatumConstructionException>();
        if (notStraight is null)
            throw new InvalidOperationException("The circle should refuse the datum line query.");
        await Assert.That(notStraight.Reason).IsEqualTo(DatumFailure.NotStraight);
        await Assert.That(notStraight.Kind).IsEqualTo(DatumFailureKind.InvalidInput);

        var span = new DatumCurveSpan(circle, 0, Math.Tau);
        var pastEnd = await Assert.That(() => DatumCurveQueries.GetPointAtFraction(span, 1.5)).Throws<DatumConstructionException>();
        if (pastEnd is null)
            throw new InvalidOperationException("The fraction beyond the curve should be refused.");
        await Assert.That(pastEnd.Reason).IsEqualTo(DatumFailure.PastEnd);
        await Assert.That(pastEnd.Kind).IsEqualTo(DatumFailureKind.OutsideDomain);
        await Assert.That(pastEnd.Fraction.GetValueOrDefault(double.NaN)).IsEqualTo(1.5);
    }

    [Test]
    public async Task Should_classify_the_record_vertex_and_local_projection_refusals()
    {
        var rectangle = BrepPrimitives.CreatePlanarRectangle(XY, 2, 3);
        var record = BrepConverter.ToRecord(rectangle);
        var noVertex = await Assert.That(() => DatumOperations.GetNearestVertex(record with { Vertices = [] }, default))
            .Throws<DatumConstructionException>();
        if (noVertex is null)
            throw new InvalidOperationException("The body without vertices should refuse the vertex query.");
        await Assert.That(noVertex.Reason).IsEqualTo(DatumFailure.NoVertex);
        await Assert.That(noVertex.Kind).IsEqualTo(DatumFailureKind.InvalidInput);

        var face = new BrepFaceId(0);
        var support = (SplineSurfaceRecord)SurfaceConverter.ToRecord(rectangle.GetFace(face).NurbsForm);
        var numeric = record with { Faces = [record.Faces[0] with { Surface = support, Plane = null, SurfaceLabel = null }] };
        var far = new Point3d(double.MaxValue, double.MaxValue, double.MaxValue);
        var projection = await Assert.That(() => DatumOperations.GetFaceFootAndNormal(numeric, face, far))
            .Throws<DatumConstructionException>();
        if (projection is null)
            throw new InvalidOperationException("The face projection exceeds the finite arithmetic range.");
        await Assert.That(projection.Reason).IsEqualTo(DatumFailure.ProjectionDidNotConverge);
        await Assert.That(projection.Kind).IsEqualTo(DatumFailureKind.Degenerate);
        await Assert.That(projection.Face).IsEqualTo(face);
    }

    private static double Flag(bool value) => value ? 1 : 0;

    private static double[] Read(Point3d p) => [p.X, p.Y, p.Z];

    private static double[] Read(Vector3d v) => [v.X, v.Y, v.Z];

    private static double[] Read(Line3d l) => [.. Read(l.Origin), .. Read(l.Direction)];

    private static double[] Read(Frame3d p) => [.. Read(p.Origin), .. Read(p.XAxis), .. Read(p.YAxis), .. Read(p.ZAxis)];

    private static double[] Read((int Index, double Distance) value) => [value.Index, value.Distance];

    private static async Task Compare(string key, Func<double[]> construct)
    {
        double[] actual;
        try
        {
            actual = [1, .. construct()];
        }
        catch (DatumConstructionException error)
        {
            await Assert.That(error.Kind).IsEqualTo(error.Reason == DatumFailure.NoPoints
                ? DatumFailureKind.InvalidInput : DatumFailureKind.Degenerate).Because(key);
            actual = [error.Reason switch
            {
                DatumFailure.ParallelPlanes => 0,
                DatumFailure.ParallelLines => -1,
                DatumFailure.LineParallelToPlane => -2,
                DatumFailure.LineSquareToPlane => -3,
                DatumFailure.CoincidentPoints => -4,
                DatumFailure.CollinearPoints => -5,
                DatumFailure.PointOnAxis => -6,
                DatumFailure.NotCoplanar => -7,
                DatumFailure.NoDirection => -8,
                DatumFailure.NoPoints => -9,
                _ => throw new InvalidOperationException("Unexpected datum refusal."),
            }];
        }
        catch (ArgumentException)
        {
            actual = [-10];
        }
        catch (ArithmeticException)
        {
            actual = [-11];
        }
        await CompareValues(key, actual);
    }

    private static async Task CompareValues(string key, double[] actual)
    {
        var reference = await SolidCoreReference.ReadObservations("datum_construction", "TEDTOOLKIT_DATUM_CONSTRUCTION_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-10).Because($"{key}, value {i}");
    }
}
