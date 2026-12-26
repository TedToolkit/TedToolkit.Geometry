// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceMinimumRadiusParityTests
{
    [Test]
    public async Task Should_treat_planar_faces_and_flat_spline_faces_as_having_no_radius()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        await Assert.That(box.GetFaceMinimumRadius(new(0))).IsNull();
        await Assert.That(BrepOperations.GetFaceMinimumRadius(BrepConverter.ToRecord(box), new(0))).IsNull();

        var plane = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var splineSheet = BrepPrimitives.CreateRectangularSplineSheet(plane, null);
        await Assert.That(splineSheet.GetFaceMinimumRadius(new(0))).IsNull();
        await Assert.That(() => splineSheet.GetFaceMinimumRadius(new(1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => splineSheet.GetFaceMinimumRadius(new(0), new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => BrepOperations.GetFaceMinimumRadius(BrepConverter.ToRecord(splineSheet), new(0), new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_measure_the_constant_principal_radius_of_a_translated_cylinder_in_the_portable_query()
    {
        var origin = new Point3d(7, -3, 2);
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(origin.OffsetFrom(default)), 5, 4);
        var id = FaceWithLabel<CylinderFaceLabel>(cylinder);
        var measured = BrepOperations.GetFaceMinimumRadius(BrepConverter.ToRecord(cylinder), id);
        await Assert.That(measured.HasValue).IsTrue();
        var radius = measured.GetValueOrDefault();
        await Assert.That(radius.Radius).IsEqualTo(5d).Within(1e-8);
        await Assert.That(double.Hypot(radius.Point.X - origin.X, radius.Point.Y - origin.Y)).IsEqualTo(5d).Within(1e-8);
        await Assert.That(radius.Point.Z >= 2 - 1e-9 && radius.Point.Z <= 6 + 1e-9).IsTrue();
    }

    [Test]
    public async Task Should_find_the_conical_radius_at_the_small_end_of_the_trimmed_face()
    {
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 4, 2, 3);
        var measured = cone.GetFaceMinimumRadius(FaceWithLabel<ConeFaceLabel>(cone));
        await Assert.That(measured.HasValue).IsTrue();
        var radius = measured.GetValueOrDefault();
        // At distance r from the cone axis the circumferential principal radius
        // is r sqrt(1 + (dr/dz)^2). The other principal curvature is zero.
        var expected = 2 * double.Hypot(1, 2d / 3);
        await Assert.That(radius.Radius).IsEqualTo(expected).Within(1e-7);
        await Assert.That(radius.Point.Z).IsEqualTo(3d).Within(1e-7);
    }

    [Test]
    public async Task Should_find_an_interior_spline_curvature_maximum()
    {
        // S(u,v)=(u,v,(u-1/2)^2). Its largest principal curvature is 2 at u=1/2.
        var surface = ParabolicSurface(twoDirections: false);
        var body = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var measured = body.GetFaceMinimumRadius(new(0));
        await Assert.That(measured.HasValue).IsTrue();
        var radius = measured.GetValueOrDefault();
        await Assert.That(radius.Radius).IsEqualTo(.5).Within(1e-9);
        await Assert.That(radius.Point.X).IsEqualTo(.5).Within(1e-8);
        await Assert.That(radius.Point.Z).IsEqualTo(0d).Within(1e-9);
    }

    [Test]
    public async Task Should_exclude_a_sharp_region_removed_by_an_actual_inner_trim_loop()
    {
        // S(u,v)=(u,v,(u-1/2)^2+(v-1/2)^2) is sharpest at its center.
        // Removing (.4,.6)^2 leaves that maximum outside the face. The next
        // principal radius occurs at the nearest points on the inner boundary.
        var surface = ParabolicSurface(twoDirections: true);
        var outer = Rectangle(0, 1, clockwise: false);
        var hole = Rectangle(.4, .6, clockwise: true);
        var full = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var trimmed = BrepPrimitives.CreateTrimmedSurfaceSheet(surface, [outer, hole]);
        var complete = full.GetFaceMinimumRadius(new(0));
        await Assert.That(complete.HasValue).IsTrue();
        await Assert.That(complete.GetValueOrDefault().Radius).IsEqualTo(.5).Within(1e-9);

        var measured = trimmed.GetFaceMinimumRadius(new(0));
        await Assert.That(measured.HasValue).IsTrue();
        var radius = measured.GetValueOrDefault();
        await Assert.That(radius.Radius).IsEqualTo(.5 * Math.Sqrt(1.04)).Within(1e-6);
        await Assert.That(Math.Max(Math.Abs(radius.Point.X - .5), Math.Abs(radius.Point.Y - .5))).IsEqualTo(.1).Within(1e-6);

        ImmutableArray<ICurve3d> Rectangle(double lo, double hi, bool clockwise)
        {
            var interval = new ParameterInterval(lo, hi);
            BSplineCurve[] sides =
            [
                surface.CreateIsoCurveAtV(lo, interval),
                surface.CreateIsoCurveAtU(hi, interval),
                surface.CreateIsoCurveAtV(hi, interval).Reverse(),
                surface.CreateIsoCurveAtU(lo, interval).Reverse(),
            ];
            if (clockwise)
            {
                Array.Reverse(sides);
                sides = Array.ConvertAll(sides, side => side.Reverse());
            }
            return [.. sides];
        }
    }

    [Test]
    public async Task Should_measure_the_retained_exact_definition_of_a_circular_blend()
    {
        var first = new RollingBallSupport(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), 1);
        var second = new RollingBallSupport(new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1)), 1);
        var leader = new LineSegment3d(new(1, 0, 1), new(1, 3, 1));
        var firstSeed = new BSplineCurve2d(1, [new(1, 0), new(1, 3)], [0, 0, 1, 1]);
        var secondSeed = new BSplineCurve2d(1, [new(0, 1), new(3, 1)], [0, 0, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, firstSeed, secondSeed);
        const double tolerance = 1e-7;
        if (!definition.TryCreateSplineForm(tolerance, out var certified))
            throw new InvalidOperationException("The circular blend has no certified spline form.");
        var body = BrepPrimitives.CreateRectangularSplineSheet(certified.NurbsForm, null)
            .WithProceduralBlend(new(0), definition, tolerance);
        var measured = body.GetFaceMinimumRadius(new(0));
        await Assert.That(measured.HasValue).IsTrue();
        var radius = measured.GetValueOrDefault();
        await Assert.That(radius.Radius).IsEqualTo(1d).Within(1e-7);
        await Assert.That(radius.Point.Y >= -tolerance && radius.Point.Y <= 3 + tolerance).IsTrue();
    }

    private static BSplineSurface ParabolicSurface(bool twoDirections)
    {
        double[] quadratic = [.25, -.25, .25];
        if (!twoDirections)
            return new(2, 1,
                [new(0, 0, quadratic[0]), new(0, 1, quadratic[0]),
                    new(.5, 0, quadratic[1]), new(.5, 1, quadratic[1]),
                    new(1, 0, quadratic[2]), new(1, 1, quadratic[2])],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var points = new Point3d[9];
        for (var u = 0; u < 3; u++)
            for (var v = 0; v < 3; v++)
                points[3 * u + v] = new(u * .5, v * .5, quadratic[u] + quadratic[v]);
        return new(2, 2, points, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }

    private static BrepFaceId FaceWithLabel<T>(Brep body) where T : IBrepFaceLabel =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is T);
}
