// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/curve_surface_gap.rs::point_face_gap_bound_covers_plane_cylinder_sphere_and_bspline.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TryBoundPointToFaceGapTests
{
    private const double Lift = 3.5e-4;

    /// <summary>Encloses the normal displacement at the specified witness on each pinned support.</summary>
    [Test]
    [Arguments("plane", 1e-9)]
    [Arguments("cylinder", 1e-7)]
    [Arguments("sphere", 1e-9)]
    [Arguments("spline", 1e-9)]
    public async Task Should_bound_the_pinned_face_support_witness(string geometry, double slack)
    {
        var body = geometry switch
        {
            "plane" => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 3),
            "cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 4),
            "sphere" => BrepPrimitives.CreateSphere(Frame3d.Identity, 4),
            _ => BrepPrimitives.CreateSurfaceSheet(FlatSpline()),
        };
        var face = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(i => IsSelected(body.GetFace(new(i)))));
        var surface = new BrepFaceSurface3d(body.GetFace(face));
        var uv = Center(surface);
        var held = surface.Evaluate(uv);
        var direction = geometry switch
        {
            "cylinder" => new Vector3d(held.X, held.Y, 0),
            "sphere" => new Vector3d(held.X, held.Y, held.Z),
            _ => new Vector3d(0, 0, 1),
        };
        var point = held.Along(direction.Divide(direction.Length), Lift);
        var measured = point.OffsetFrom(held).Length;

        var bounded = body.TryBoundPointToFaceGap(face, point, uv, out var upperBound);

        await Assert.That(bounded).IsTrue();
        await Assert.That(measured).IsEqualTo(Lift).Within(1e-12);
        await Assert.That(upperBound).IsGreaterThanOrEqualTo(Math.BitDecrement(measured));
        await Assert.That(upperBound).IsLessThanOrEqualTo(measured + slack);

        bool IsSelected(BrepFace f) => geometry switch
        {
            "plane" => f.Plane is { } plane && Math.Abs(plane.Evaluate(1, 1).Z - 3) < 1e-10 && plane.AxisU.Z == 0 && plane.AxisV.Z == 0,
            "cylinder" => f.SurfaceLabel is CylinderFaceLabel,
            "sphere" => f.SurfaceLabel is SphereFaceLabel,
            _ => f.Plane is null && f.SurfaceLabel is null,
        };
    }

    /// <summary>Clamps the hint to the modeled rectangle and measures the selected point even when a closer foot exists.</summary>
    [Test]
    public async Task Should_use_the_clamped_modeled_witness()
    {
        var body = BrepPrimitives.CreateSurfaceSheet(FlatSpline(), new Bounds2d(.25, .125, .75, .875));
        var point = new Point3d(1, 1, 3 + Lift);
        var witness = new Point3d(.5, 1.75, 3);
        var distance = point.OffsetFrom(witness).Length;

        var bounded = body.TryBoundPointToFaceGap(new(0), point, new(.125, .95), out var upperBound);

        await Assert.That(bounded).IsTrue();
        await Assert.That(upperBound).IsGreaterThanOrEqualTo(Math.BitDecrement(distance));
        await Assert.That(upperBound).IsLessThanOrEqualTo(distance + 1e-9);
        await Assert.That(upperBound).IsGreaterThan(.9);
    }

    /// <summary>Uses the represented modeled boundary after extracting it from the natural spline.</summary>
    [Test]
    public async Task Should_use_the_extracted_boundary_point_at_the_clamped_parameter()
    {
        const double x = 16_777_216;
        var ulp = Math.BitIncrement(x) - x;
        var endX = x + 3 * ulp;
        double[] knots = [0, 0, 1, 1];
        var spline = new BSplineSurface(1, 1,
            [new(x, 0, 0), new(x, 0, 1), new(endX, 2, 0), new(endX, 2, 1)], knots, knots);
        var body = BrepPrimitives.CreateSurfaceSheet(spline, new Bounds2d(.5, 0, 1, 1));
        var modeled = body.GetFace(new(0)).Surface;
        var witness = modeled.Evaluate(.5, 0);

        var bounded = body.TryBoundPointToFaceGap(new(0), witness, default, out var upperBound);

        // The original form lands halfway between represented X coordinates. The extracted end
        // carries the rounded coordinate, so its interval can be tighter than the original one.
        var enclosed = spline.TryGetPointBounds(new(.5, 0), out var natural);
        await Assert.That(enclosed).IsTrue();
        var oldReach = Math.Max(Math.Abs(witness.X - natural.Min.X), Math.Abs(witness.X - natural.Max.X));
        await Assert.That(oldReach).IsGreaterThan(1.5 * ulp);
        await Assert.That(bounded).IsTrue();
        await Assert.That(upperBound).IsLessThan(1.5 * ulp);
    }

    /// <summary>Retains a finite distance bound at a scale where directly squaring the coordinate differences overflows.</summary>
    [Test]
    public async Task Should_scale_the_norm_before_squaring()
    {
        var body = BrepPrimitives.CreateSurfaceSheet(FlatSpline());
        var point = new Point3d(1e200, -2e200, 3e200);
        var expected = Math.Sqrt(14) * 1e200;

        var bounded = body.TryBoundPointToFaceGap(new(0), point, default, out var upperBound);

        await Assert.That(bounded).IsTrue();
        await Assert.That(upperBound).IsGreaterThanOrEqualTo(Math.BitDecrement(expected));
        await Assert.That(upperBound).IsLessThanOrEqualTo(expected * (1 + 1e-12));
    }

    /// <summary>Reports failure with zero output when the witness or its finite distance cannot be enclosed.</summary>
    [Test]
    public async Task Should_refuse_nonfinite_inputs_and_an_unrepresentable_distance()
    {
        var body = BrepPrimitives.CreateSurfaceSheet(FlatSpline());
        (Point3d Point, Point2d Hint)[] cases =
        [
            (new(double.PositiveInfinity, 1, 1), default),
            (default, new(double.NaN, 0)),
            (new(double.MaxValue, double.MaxValue, 0), default),
        ];

        foreach (var (point, hint) in cases)
        {
            var bounded = body.TryBoundPointToFaceGap(new(0), point, hint, out var upperBound);
            await Assert.That(bounded).IsFalse();
            await Assert.That(upperBound).IsEqualTo(0d);
        }
    }

    /// <summary>Rejects an invalid face index and observes a cancellation before evaluating the support.</summary>
    [Test]
    public async Task Should_validate_the_face_and_observe_cancellation()
    {
        var body = BrepPrimitives.CreateSurfaceSheet(FlatSpline());

        await Assert.That(() => body.TryBoundPointToFaceGap(new(1), default, default, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryBoundPointToFaceGap(new(0), default, default, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface FlatSpline() => new(1, 1,
        [new(0, 0, 3), new(0, 2, 3), new(2, 0, 3), new(2, 2, 3)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static Point2d Center(BrepFaceSurface3d surface) => new(surface.Domain.U.Evaluate(.5), surface.Domain.V.Evaluate(.5));
}
