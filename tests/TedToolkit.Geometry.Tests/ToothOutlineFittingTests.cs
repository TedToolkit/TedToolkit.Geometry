// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fitting and end-to-end profile cases in solidcore/src/teeth/tests/fit.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class ToothOutlineFittingTests
{
    private const double FitTolerance = .007;
    private const double SourceTolerance = .00012;

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(5)]
    [Arguments(9)]
    public async Task Should_match_each_degree_of_a_symmetric_fit_and_certify_its_deviation(int degree)
    {
        var source = HalfCircle();
        var result = source.FitSplines(FitTolerance, degree);
        var spline = ((ToothOutlinePiece.Spline)result.Outline.ToothPieces.Single()).Curve;
        await SplineSpaceTests.Match(Describe(spline), await Expected($"symmetric-{degree}"), "half-circle spline");
        var nativeBound = await Expected($"bounded-{degree}");
        var bound = result.DeviationBounds.Single()!.Value;
        await Assert.That(result.SourceTolerance).IsEqualTo(nativeBound[0]);
        await Assert.That(bound).IsEqualTo(nativeBound[1]).Within(1e-10);
        await Assert.That(bound).IsLessThanOrEqualTo(FitTolerance);
        await Assert.That(spline.Evaluate(0)).IsEqualTo(source.ToothPieces[0].Start);
        await Assert.That(spline.Evaluate(1)).IsEqualTo(source.ToothPieces[0].End);
        for (var i = 0; i <= 128; i++)
        {
            var p = spline.Evaluate(i / 128d);
            var q = spline.Evaluate(1 - i / 128d);
            await Assert.That(p.DistanceTo(new(q.X, -q.Y))).IsLessThan(1e-12);
            await Assert.That(Math.Abs(double.Hypot(p.X, p.Y) - 3)).IsLessThanOrEqualTo(bound);
        }
    }

    [Test]
    public async Task Should_match_cubic_bezier_controls_and_exactly_shared_endpoints()
    {
        var result = HalfCircle().FitSplines(FitTolerance);
        var spline = (ToothOutlinePiece.Spline)result.Outline.ToothPieces.Single();
        var controls = spline.Curve.GetBezierControlSpans();
        var derived = new ToothSectionPiece(spline).GetProfileSegments(FitTolerance);
        var same = derived.Segments.Select((segment, i) => ((ProfileBezier)segment).Controls.SequenceEqual(controls[i])).All(value => value);
        await SplineSpaceTests.Match([same ? 1 : 0, 1, controls.Length, .. controls.SelectMany(c => c.SelectMany(Coordinates))],
            await Expected("beziers"), "cubic Bézier controls");
        await Assert.That(controls.Length).IsGreaterThan(1);
        for (var i = 0; i < controls.Length - 1; i++)
        {
            await Assert.That(controls[i][^1]).IsEqualTo(controls[i + 1][0]);
            await Assert.That(derived.Joints[i]).IsEqualTo(controls[i][^1]);
        }
    }

    [Test]
    public async Task Should_fit_real_involute_flanks_and_fillets_and_close_both_tooth_space_sections()
    {
        const double tolerance = .001;
        var source = InvoluteShaft().CreateOutline(1e-6);
        var fit = source.FitSplines(tolerance);
        var output = fit.Outline;
        await CheckFittedPieces(source, fit, tolerance);
        var loop = output.CreateLoop();
        var outer = output.MaximumRadius + .5;
        var toothSpace = output.GetSpaceSection(0, outer);
        var cutter = toothSpace.CreateCutterSection(output.MinimumRadius, 5, outer, tolerance)!;
        var radial = toothSpace.CreateRadialSection(outer, tolerance);
        foreach (var segments in new[] { loop.Segments, cutter.Segments, radial.Segments })
            await Assert.That(new PlanarProfileLoop(segments).IsClosed(1e-10)).IsTrue();

        var expected = await Expected("involute-section");
        await SplineSpaceTests.Match([output.ToothCount, output.ToothPieces.Length, fit.DeviationBounds.Count(v => v.HasValue),
            fit.SourceTolerance, output.Tolerance], expected[..5], "involute structure and tolerance");
        await Assert.That(output.MinimumRadius).IsEqualTo(expected[5]).Within(tolerance);
        await Assert.That(output.MaximumRadius).IsEqualTo(expected[6]).Within(tolerance);
        await Assert.That(loop.Pieces.Length).IsEqualTo((int)expected[7]);
        await SplineSpaceTests.Match([cutter.MiddleAngleRadians, cutter.LocalBefore.X, cutter.LocalBefore.Y, cutter.LocalAfter.X, cutter.LocalAfter.Y,
            cutter.AxisDirection.X, cutter.AxisDirection.Y, Flag(cutter.FloorSpans.SequenceEqual(radial.FloorSpans)),
            Flag(cutter.Joints.SequenceEqual(radial.Joints))], expected[8..], "involute cutter geometry");

        var splines = output.ToothPieces.OfType<ToothOutlinePiece.Spline>().ToArray();
        for (var k = 0; k < splines.Length / 2; k++)
        {
            var forward = splines[k];
            var reflection = splines[^(k + 1)];
            await Assert.That(forward.Role).IsEqualTo(reflection.Role);
            for (var i = 0; i <= 32; i++)
            {
                var a = forward.Curve.Evaluate(i / 32d);
                var b = reflection.Curve.Evaluate(1 - i / 32d);
                await Assert.That(a.DistanceTo(new(b.X, -b.Y))).IsLessThan(1e-11);
            }
        }
        await CheckTangent(splines[0], splines[1]);
    }

    [Test]
    public async Task Should_fit_an_internal_involute_without_moving_authored_arcs()
    {
        var fit = new InvoluteHubFit(.06, .5, .2, .3, .05);
        await Assert.That(fit.TryCreateHub(InvoluteShaft(), out var hub, out _)).IsTrue();
        var source = hub.CreateOutline(1e-6);
        var result = source.FitSplines(1e-3);
        await CheckFittedPieces(source, result, 1e-3);
        var loop = result.Outline.CreateLoop();
        await Assert.That(new PlanarProfileLoop(loop.Segments).IsClosed(1e-10)).IsTrue();
        await SplineSpaceTests.Match([result.Outline.ToothCount, result.Outline.ToothPieces.Length,
            result.DeviationBounds.Count(v => v.HasValue), loop.Pieces.Length], await Expected("involute-hub"), "involute hub structure");
    }

    [Test]
    [Arguments("flat-run")]
    [Arguments("arc-run")]
    public async Task Should_replace_a_connected_run_with_one_bezier_with_matching_end_tangents(string key)
    {
        const double tolerance = .015;
        var line = new ToothOutlinePiece.Line(new(2, -1), new(2, 0), ToothOutlineRole.Flank);
        ToothOutlinePiece next = key == "flat-run" ? new ToothOutlinePiece.Line(new(2, 0), new(2, 1), ToothOutlineRole.Root)
            : new ToothOutlinePiece.Arc(default, 2, 0, .35, ToothOutlineRole.Tip);
        var fit = ToothOutlineFitting.FitBezierRun([line, next], tolerance);
        var curve = fit.Piece.Curve;
        var native = await Expected(key);
        await Assert.That(curve.Degree).IsEqualTo((int)native[1]);
        await Assert.That(fit.Piece.Role).IsEqualTo(ToothOutlineRole.Flank);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(tolerance);
        await Assert.That(native[0]).IsLessThanOrEqualTo(tolerance);
        await Assert.That(fit.Piece.Start).IsEqualTo(line.Start);
        await Assert.That(fit.Piece.End).IsEqualTo(next.End);
        var actual = Describe(curve);
        if (key == "flat-run")
            await SplineSpaceTests.Match(actual, native[1..], "straight joined run");
        else
            for (var i = 1; i <= 10; i++)
                await Assert.That(actual[^i]).IsEqualTo(native[^i]).Within(tolerance);
        var start = curve.ControlPoints[1].OffsetFrom(curve.ControlPoints[0]);
        var end = curve.ControlPoints[^1].OffsetFrom(curve.ControlPoints[^2]);
        var expectedEnd = next is ToothOutlinePiece.Arc ? new Vector2d(-Math.Sin(.35), Math.Cos(.35)) : new Vector2d(0, 1);
        await Assert.That(Math.Abs(start.X) < 1e-12 && start.Y > 0).IsTrue();
        await Assert.That(Math.Abs(end.Cross(expectedEnd)) < 1e-12 && end.Dot(expectedEnd) > 0).IsTrue();
    }

    [Test]
    public async Task Should_preserve_exact_pieces_and_refuse_invalid_fit_requests()
    {
        var straight = new StraightSplineShaftProfile(6, 28, 23, 6, .3, ToothTipFinish.Chamfer(.3)).CreateOutline(.001);
        var found = straight.FitSplines(.001);
        await SplineSpaceTests.Match([Flag(found.Outline.ToothPieces.SequenceEqual(straight.ToothPieces)), found.DeviationBounds.Count(v => v.HasValue)],
            await Expected("unchanged"), "unchanged exact pieces");
        var sampled = HalfCircle();
        await SplineSpaceTests.Match(Enumerable.Repeat(1d, 6).ToArray(), await Expected("refusals"), "typed refusals");
        await Refuses(() => sampled.FitSplines(.001), ToothFitRefusal.SourceTooCoarse);
        await Assert.That(() => sampled.FitSplines(FitTolerance, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sampled.FitSplines(FitTolerance, 10)).Throws<ArgumentOutOfRangeException>();
        await Refuses(() => straight.FitSplines(1e-14), ToothFitRefusal.ToleranceTooFine);
        await Refuses(() => ToothOutlineFitting.FitBezierRun([], .001), ToothFitRefusal.EmptyRun);
        await Refuses(() => ToothOutlineFitting.FitBezierRun([new ToothOutlinePiece.Line(new(2, -1), new(2, 0), ToothOutlineRole.Flank),
            new ToothOutlinePiece.Line(new(2.01, 0), new(2, 1), ToothOutlineRole.Root)], .015), ToothFitRefusal.OpenRun);
    }

    private static async Task CheckFittedPieces(ToothOutline source, FittedToothOutline fit, double tolerance)
    {
        for (var i = 0; i < source.ToothPieces.Length; i++)
        {
            var piece = source.ToothPieces[i];
            var fitted = fit.Outline.ToothPieces[i];
            await Assert.That(fitted.Role).IsEqualTo(piece.Role);
            if (piece is not ToothOutlinePiece.Polyline sampled)
            {
                await Assert.That(ReferenceEquals(fitted, piece)).IsTrue();
                await Assert.That(fit.DeviationBounds[i]).IsNull();
                continue;
            }
            var curve = ((ToothOutlinePiece.Spline)fitted).Curve;
            var bound = fit.DeviationBounds[i]!.Value;
            await Assert.That(bound).IsLessThanOrEqualTo(tolerance);
            await Assert.That(curve.Evaluate(0)).IsEqualTo(piece.Start);
            await Assert.That(curve.Evaluate(1)).IsEqualTo(piece.End);
            for (var k = 1; k < 32; k++)
            {
                var p = curve.Evaluate(k / 32d);
                var distance = double.PositiveInfinity;
                for (var j = 1; j < sampled.Points.Length; j++)
                    distance = Math.Min(distance, ToothCurveSampling.DistanceToChord(p, sampled.Points[j - 1], sampled.Points[j]));
                await Assert.That(distance).IsLessThanOrEqualTo(bound);
            }
        }
    }

    private static async Task CheckTangent(ToothOutlinePiece.Spline before, ToothOutlinePiece.Spline after)
    {
        var left = before.Curve.ControlPoints.ToArray();
        var right = after.Curve.ControlPoints.ToArray();
        var a = left[^1].OffsetFrom(left[^2]);
        var b = right[1].OffsetFrom(right[0]);
        await Assert.That(Math.Abs(Math.Atan2(a.Cross(b), a.Dot(b)))).IsLessThan(1e-10);
    }

    private static ToothOutline HalfCircle()
    {
        var points = Enumerable.Range(0, 193).Select(i => -Math.PI / 2 + Math.PI * i / 192)
            .Select(a => new Point2d(3 * Math.Cos(a), 3 * Math.Sin(a)));
        return ToothOutline.Create(2, [new ToothOutlinePiece.Polyline([.. points], ToothOutlineRole.Flank)], SourceTolerance);
    }

    private static InvoluteShaftProfile InvoluteShaft() => new(1.5, 20, 30, .5, .85, 0, .4, 0);

    private static double[] Describe(ToothSplineCurve curve) => [curve.Degree, curve.ControlPoints.Length, .. curve.Knots,
        .. curve.ControlPoints.ToArray().SelectMany(Coordinates), .. new[] { 0d, .17, .5, .83, 1 }.SelectMany(u => Coordinates(curve.Evaluate(u)))];

    private static double[] Coordinates(Point2d point) => [point.X, point.Y];
    private static double Flag(bool value) => value ? 1 : 0;

    private static async Task<double[]> Expected(string key) =>
        (await SolidCoreReference.ReadObservations("tooth_fitting", "TEDTOOLKIT_TOOTH_FITTING_REFERENCE"))[key];

    private static async Task Refuses(Action work, ToothFitRefusal reason)
    {
        var exception = await Assert.That(work).Throws<ToothFitException>();
        await Assert.That(exception?.Reason).IsEqualTo(reason);
    }
}
