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
}
