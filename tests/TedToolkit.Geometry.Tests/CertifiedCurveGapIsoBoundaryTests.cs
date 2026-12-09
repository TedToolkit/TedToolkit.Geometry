// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the arc and ruling witnesses in query/curve_surface_gap/cone_residual.rs to stored isoparametric boundaries.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedCurveGapIsoBoundaryTests
{
    /// <summary>Certifies rational rims and straight rulings in either chart order and traversal.</summary>
    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, true, true)]
    [Arguments(true, false, true)]
    [Arguments(true, true, false)]
    public async Task Should_bound_the_stored_conic_side_without_a_point_drop(bool cylinder, bool swapped, bool reversed)
    {
        const double radius = 10;
        const double height = 3;
        var frame = swapped || reversed ? Frame3d.Identity.Translate(new(144, -70, 21)) : Frame3d.Identity;
        var analytic = (cylinder ? SurfaceOfRevolution3d.CreateBoundedCylinder(frame, radius, height) :
            SurfaceOfRevolution3d.CreateCone(frame, radius, 7, height)).WithStepDomain(new(20, 0, 80, height));
        var form = analytic.ToBSplineSurface();
        var rim = form.CreateIsoCurveAtV(form.DomainV.Start);
        var ruling = form.CreateIsoCurveAtU(form.DomainU.End);
        await Assert.That(rim.Weights.Length == 3 && rim.Weights[1] is > 0 and < 1).IsTrue();
        await Assert.That(ruling.Degree).IsEqualTo(1);
        var label = cylinder ? (IBrepFaceLabel)new CylinderFaceLabel(frame, radius) : new ConeFaceLabel(frame, radius, -Math.PI / 4);
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateRectangularSplineSheet(swapped ? form.SwapUV() : form, label));
        record.ValidateTopology(requireMatchingTrimParameters: true);

        foreach (var side in new[] { rim, ruling })
        {
            var curve = CurveConverter.ToRecord(reversed ? side.Reverse() : side);
            var proved = BrepOperations.TryBoundCurveToFaceGap(record, new(0), curve, out var bound,
                resolution: 0, sufficientBound: 0);
            await Assert.That(proved).IsTrue();
            await Assert.That(bound).IsEqualTo(0d);
        }
    }

    /// <summary>Checks that an exact boundary witness cannot extend outside the requested target rectangle.</summary>
    [Test]
    public async Task Should_honor_the_target_window_for_an_exact_boundary_arc()
    {
        var form = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 4, 3)
            .WithStepDomain(new(20, 0, 80, 3)).ToBSplineSurface();
        var whole = form.ActiveSurfaceBounds;
        var rim = form.CreateIsoCurveAtV(whole.Min.Y);
        var half = new ParameterInterval(whole.Min.X, whole.U.Evaluate(.5));
        var retained = new Bounds2d(half, whole.V);
        var removed = new Bounds2d(whole.U, new(1, whole.Max.Y));

        var exact = rim.TryBoundSurfaceGapTo(form, out var zero, interval: half, targetDomain: retained,
            resolution: 0, sufficientBound: 0);
        await Assert.That(exact).IsTrue();
        await Assert.That(zero).IsEqualTo(0d);

        // Moving the target's lower height to 1 makes the exact gap of the original lower rim one model unit.
        var proved = rim.TryBoundSurfaceGapTo(form, out var separated, targetDomain: removed, sufficientBound: 1.001);
        await Assert.That(proved).IsTrue();
        await Assert.That(separated).IsGreaterThanOrEqualTo(1 - 1e-12);
        await Assert.That(separated).IsLessThanOrEqualTo(1.001);
        await Assert.That(() => rim.TryBoundSurfaceGapTo(form, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Bounds both sides of a ruled patch at its collapsed corner and a displaced copy of its curved side.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_bound_the_gap_from_a_collapsed_ruled_corner(bool transposed, bool reversed)
    {
        // solidcore/src/query/curve_surface_gap.rs::a_side_from_a_collapsed_corner_is_bounded_by_its_distance.
        const double floor = 1e-6;
        const double displacement = .5;
        const double radius = 6000;
        const double control = .5522847498307934 * radius;
        double[] cubic = [0, 0, 0, 0, 1, 1, 1, 1];
        double[] linear = [0, 0, 1, 1];
        Point3d[] a = [new(0, -radius, 0), new(control, -radius, 0), new(radius, -control, 0), new(radius, 0, 0)];
        var b = Enumerable.Range(0, 4).Select(i =>
        {
            var t = i / 3d;
            return new Point3d(3000 * t, -radius + 4500 * t, 5000 * t);
        }).ToArray();
        var support = transposed ? new BSplineSurface(1, 3, [.. a, .. b], linear, cubic)
            : new BSplineSurface(3, 1, a.Zip(b).SelectMany(pair => new[] { pair.First, pair.Second }).ToArray(), cubic, linear);

        foreach (var row in new[] { a, b })
        {
            var onSupport = Curve(row);
            var bounded = onSupport.TryBoundSurfaceGapTo(support, out var upper, resolution: floor);
            await Assert.That(bounded).IsTrue();
            await Assert.That(upper).IsLessThanOrEqualTo(2 * floor);
        }

        // Every support control has Z >= 0, and its lower side matches the shifted curve in X and Y.
        var shifted = Curve(a.Select(p => p with { Z = p.Z - displacement }).ToArray());
        var moved = shifted.TryBoundSurfaceGapTo(support, out var shiftedUpper, resolution: floor);
        await Assert.That(moved).IsTrue();
        await Assert.That(shiftedUpper).IsGreaterThanOrEqualTo(displacement);
        await Assert.That(shiftedUpper).IsLessThanOrEqualTo(displacement * (1 + 2e-3) + 2 * floor);

        BSplineCurve Curve(Point3d[] points) => new(3, reversed ? [.. points.Reverse()] : points, cubic);
    }
}
