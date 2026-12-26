// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the placement cases in cad-geom/src/helix.rs and solidcore-ops/src/curve.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class HelixPlacementParityTests
{
    private static readonly CylinderSurface3d Tube = new(default, 10);
    private static readonly HelixRequest Three = new(HelixInput.Turns, Turns: 3);

    [Test]
    public async Task Should_snap_the_winding_in_the_requested_direction_on_the_selected_cylinder()
    {
        var body = BrepPrimitives.CreateCylinder(default, 10, 30);
        var request = Three with { End = new(90) };
        var right = Place(body, request);
        var left = Place(body, request with { RightHanded = false });
        await Assert.That(right.Turns).IsEqualTo(3.25).Within(1e-12);
        await Assert.That(left.Turns).IsEqualTo(2.75).Within(1e-12);
        await Assert.That(right.Start.OffsetFrom(new(10, 0, 0)).Length).IsLessThan(1e-9);
        await Assert.That(left.End.OffsetFrom(new(0, 10, 30)).Length).IsLessThan(1e-9);
        await Assert.That(right.Pitch).IsEqualTo(30 / 3.25).Within(1e-9);
        foreach (var item in new[] { right, left })
        {
            var curve = Fit(item);
            await Assert.That(curve.Evaluate(0).OffsetFrom(item.Start).Length).IsLessThan(1e-9);
            await Assert.That(curve.Evaluate(1).OffsetFrom(item.End).Length).IsLessThan(1e-9);
            await Assert.That(Math.Sign(curve.Evaluate(.01).Y)).IsEqualTo(item.RightHanded ? 1 : -1);
        }
        await Assert.That(body.PlaceHelix(new(1), Three, out _)).IsEqualTo(HelixRefusal.Surface);
        var flat = BrepPrimitives.CreateCone(default, 10, 10 + 1e-11, 100);
        await Assert.That(flat.PlaceHelix(new(0), Three, out _)).IsEqualTo(HelixRefusal.Surface);
    }

    [Test]
    public async Task Should_start_at_the_small_end_of_a_cone_and_reverse_when_a_point_selects_the_top()
    {
        var cone = BrepPrimitives.CreateCone(default, 20, 10, 10);
        var winding = Place(cone, Three);
        await Assert.That(winding.StartRadius).IsEqualTo(10d).Within(1e-9);
        await Assert.That(winding.EndRadius).IsEqualTo(20d).Within(1e-9);
        await Assert.That(winding.Height).IsEqualTo(10d).Within(1e-9);
        await Assert.That(winding.Frame.ZAxis.Z).IsEqualTo(-1d).Within(1e-12);
        var midpoint = Fit(winding).Evaluate(.5);
        await Assert.That(double.Hypot(midpoint.X, midpoint.Y)).IsEqualTo(15d).Within(winding.Tolerance);
        var top = Solve(Three with { Start = new(Point: new(12, 0, 30)) });
        await Assert.That(top.Frame.ZAxis.Z).IsEqualTo(-1d);
        await Assert.That(top.End.OffsetFrom(new(10, 0, 0)).Length).IsLessThan(1e-9);
        var support = new ConeSurface3d(default, 0, Math.PI / 4);
        await Assert.That(HelixPlacement.Place(support, new(0, 20), Three, out _)).IsEqualTo(HelixRefusal.Apex);
    }

    [Test]
    public async Task Should_match_the_point_and_angular_pitch_conditions_and_clamp_near_whole_turns()
    {
        var pitch = new HelixRequest(HelixInput.Pitch, Pitch: 7);
        var full = Solve(pitch);
        await Assert.That(full.Turns).IsEqualTo(4d);
        await Assert.That(full.Height).IsEqualTo(28d);
        var half = Solve(pitch with { Pitch = 40, End = new(180) });
        await Assert.That(half.Height).IsEqualTo(20d).Within(1e-12);
        var point = Solve(pitch with { Pitch = 6, End = new(Point: new(0, 10, 20)) });
        await Assert.That(point.Turns).IsEqualTo(3.25).Within(1e-12);
        await Assert.That(point.Pitch).IsEqualTo(20 / 3.25).Within(1e-12);
        var fixedHeight = Solve(new(HelixInput.TurnsAndPitch, 2, 4));
        await Assert.That(fixedHeight.Height).IsEqualTo(8d);
        await Assert.That(Solve(Three with { Turns = .2 }).Turns).IsEqualTo(1d);
        await Assert.That(Solve(Three with { Turns = .2, End = new(180) }).Turns).IsEqualTo(.5).Within(1e-12);
        await Assert.That(Solve(Three with { End = new(-.9e-9 * 360) }).Turns).IsEqualTo(3d);
        var onLimit = Solve(pitch with { Pitch = 30 }, new CylinderSurface3d(default, 1e6), new(1e6 + .1, 1e6 + 30.1));
        await Assert.That(onLimit.Height).IsEqualTo(30d);
    }

    [Test]
    public async Task Should_preserve_the_placement_and_constructor_refusals()
    {
        await Refuse(Three with { Turns = double.NaN }, HelixRefusal.Turns);
        await Refuse(Three with { Turns = 10001 }, HelixRefusal.Turns);
        await Refuse(new(HelixInput.Pitch, Pitch: -1), HelixRefusal.Pitch);
        await Refuse(Three with { End = new(double.PositiveInfinity) }, HelixRefusal.Angle);
        await Refuse(Three with { Start = new(Point: new(0, 0, 5)) }, HelixRefusal.PointOnAxis);
        await Refuse(Three with { Start = new(Point: new(10, 0, 5)), End = new(Point: new(0, 10, 5)) }, HelixRefusal.NoHeight);
        await Refuse(new(HelixInput.TurnsAndPitch, 2, 4, End: new(Point: new(10, 0, 8))),
            HelixRefusal.EndPointWithTurnsAndPitch);
        await Refuse(new(HelixInput.Pitch, Pitch: 40), HelixRefusal.PitchPastFace);
        await Refuse(new(HelixInput.Pitch, Pitch: 3.05e10, End: new(360e-9 * 1.001)), HelixRefusal.PitchPastFace);
        var wide = new CylinderSurface3d(default, 1e9);
        await Assert.That(HelixPlacement.Place(wide, new(0, 30), new(HelixInput.Pitch, Pitch: 30.5), out _))
            .IsEqualTo(HelixRefusal.PitchPastFace);
        var over = Solve(Three with { Turns = 124, End = new(90) });
        await Assert.That(over.Turns).IsEqualTo(124.25).Within(1e-12);
        await Assert.That(over.Fit(out var refused)).IsEqualTo(HelixFitStatus.InvalidInput);
        await Assert.That(refused).IsNull();

        var tall = Solve(Three, extent: new(0, 1.1e9));
        await Assert.That(tall.Fit(out _)).IsEqualTo(HelixFitStatus.InvalidInput);
        var limit = Solve(Three, extent: new(0, 1e9));
        await Assert.That(limit.Fit(out _)).IsEqualTo(HelixFitStatus.Success);

        static async Task Refuse(HelixRequest input, HelixRefusal expected)
        {
            await Assert.That(HelixPlacement.Place(Tube, new(0, 30), input, out var empty)).IsEqualTo(expected);
            await Assert.That(empty).IsNull();
        }
    }

    [Test]
    public async Task Should_place_zero_degrees_along_the_first_least_aligned_world_axis()
    {
        Frame3d.TryCreate(new(1, 2, 3), new(0, 0, 1), new(0, -1, 0), out var frame);
        var request = Three with { Start = new(90), End = new(90) };
        var placement = Place(BrepPrimitives.CreateCylinder(frame, 10, 30), request);
        await Assert.That(placement.Start.OffsetFrom(new(1, 2, 13)).Length).IsLessThan(1e-9);
        await Assert.That(placement.End.OffsetFrom(new(31, 2, 13)).Length).IsLessThan(1e-9);
        await Assert.That(placement.Frame.ZAxis.X).IsEqualTo(1d).Within(1e-12);
    }

    // primitive/api_curves.rs::a_long_helix_reaches_the_smallest_tolerance_over_its_documented_turns.
    [Test]
    [Arguments(15d)]
    [Arguments(60d)]
    [Arguments(124d)]
    [Arguments(124.25)]
    public async Task Should_refine_beyond_the_initial_limit_for_the_native_long_curve(double turns)
    {
        var status = BSplineCurve.FitHelix(default, turns, 5, 5, turns, true, 1e-6, out var result);
        await Assert.That(status).IsEqualTo(HelixFitStatus.Success);
        var curve = result ?? throw new InvalidOperationException("The fit returned no curve.");
        await Assert.That(curve.ControlPoints.Length).IsGreaterThan(994);
        var point = curve.Evaluate(.333);
        await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(5d).Within(1e-6);
        await Assert.That(point.Z).IsEqualTo(turns * .333).Within(1e-9);
    }

    // solidcore/tests/curve_length_bound.rs::a_helix_of_many_turns_narrows_to_the_model_tolerance.
    [Test]
    [Arguments(10d)]
    [Arguments(124d)]
    public async Task Should_enclose_the_full_many_turn_spline_in_the_native_model_zone(double turns)
    {
        var helix = Solve(new(HelixInput.Turns, Turns: turns), extent: new(0, 40));
        var curve = Fit(helix);
        await Assert.That(curve.TryGetLengthBounds(new(0, 1), 1e-5, out var bracket)).IsTrue();
        await Assert.That(bracket.Upper - bracket.Lower).IsLessThanOrEqualTo(1e-5);
        var analytic = turns * double.Hypot(Math.Tau * 10, 40 / turns);
        await Assert.That(Math.Abs(bracket.Lower - analytic)).IsLessThan(.001 * analytic);
        var previous = curve.Evaluate(0);
        var polyline = 0d;
        for (var i = 1; i <= 20000; i++)
        {
            var next = curve.Evaluate(i / 20000d);
            polyline += next.OffsetFrom(previous).Length;
            previous = next;
        }
        await Assert.That(polyline).IsLessThanOrEqualTo(bracket.Upper + 1e-9);
    }

    // geom/datum/curve/tests.rs::a_long_cubic_gives_its_middle_at_the_model_tolerance.
    [Test]
    [Arguments(10d)]
    [Arguments(100d)]
    public async Task Should_construct_the_mid_plane_on_the_native_symmetric_cubic(double scale)
    {
        var cubic = BSplineCurve.CreateCubicFromControlPoints([default, new(10 * scale, 10 * scale, 0),
            new(30 * scale, 10 * scale, 0), new(40 * scale, 0, 0)]);
        var middle = DatumCurveQueries.GetPointAtFraction(new DatumCurveSpan(cubic, 0, 1), .5);
        var plane = DatumConstruction.PlaneFromNormal(middle.Point, middle.Tangent);
        var expected = new Point3d(20 * scale, 7.5 * scale, 0);
        await Assert.That(plane.Origin.OffsetFrom(expected).Length).IsLessThanOrEqualTo(middle.ErrorBound);
        await Assert.That(middle.ErrorBound).IsLessThanOrEqualTo(DatumTolerances.Default.Linear);
        await Assert.That(plane.ZAxis.X).IsEqualTo(1d).Within(1e-9);
    }

    [Test]
    public async Task Should_locate_a_plane_on_a_long_helix_by_length_and_cancel_a_nonhelical_query()
    {
        var winding = Place(BrepPrimitives.CreateCylinder(default, 10, 40), Three with { Turns = 10 });
        var path = Fit(winding);
        var station = DatumCurveQueries.GetPointAtFraction(new DatumCurveSpan(path, 0, 1), .5);
        var plane = DatumConstruction.PlaneFromNormal(station.Point, station.Tangent);
        await Assert.That(plane.Origin.OffsetFrom(path.Evaluate(.5)).Length).IsLessThanOrEqualTo(station.ErrorBound);
        await Assert.That(station.ErrorBound).IsLessThanOrEqualTo(DatumTolerances.Default.Linear);
        await Assert.That(plane.ZAxis.Y).IsGreaterThan(.99);
        await Assert.That(plane.ZAxis.Z).IsGreaterThan(.06);

        var cubic = BSplineCurve.CreateCubicFromControlPoints([default, new(1, 2, 0), new(3, 0, 0), new(3, 5, 0)]);
        var span = new DatumCurveSpan(cubic, 0, 1);
        await Assert.That(() => DatumCurveQueries.GetPointAtFraction(span, .5, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(() => DatumCurveQueries.GetPointAtFraction(span, 1.25)).Throws<DatumConstructionException>();
        await Assert.That(cubic.TryGetLengthBounds(new(0, 1), 0, out var empty)).IsFalse();
        await Assert.That(empty).IsEqualTo(default(CurveLengthBounds));
    }

    private static HelixPlacement Place(Brep body, HelixRequest request)
    {
        var failure = body.PlaceHelix(new(0), request, out var helix);
        return helix ?? throw new InvalidOperationException($"The selected round face refused placement: {failure}.");
    }

    private static HelixPlacement Solve(HelixRequest request, ISurface3d? support = null, ParameterInterval? extent = null)
    {
        var reason = HelixPlacement.Place(support ?? Tube, extent ?? new(0, 30), request, out var helix);
        return helix ?? throw new InvalidOperationException($"Placement failed: {reason}.");
    }

    private static BSplineCurve Fit(HelixPlacement helix)
    {
        var status = helix.Fit(out var curve);
        return curve ?? throw new InvalidOperationException($"The curve could not be fitted: {status}.");
    }
}
