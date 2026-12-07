using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSplineFitTests
{
    private static Coordinate2[] Natural() => [new(0, 0), new(3, 2), new(1, 3), new(5, -1), new(-2, -2), new(2, 0)];
    private static Coordinate2[] Periodic() => [new(0, 0), new(4, 0), new(5, 3), new(1, 5), new(-1, 2), new(0, 0)];

    /// <summary>Compares every cubic coefficient and checks the natural endpoint or periodic seam conditions.</summary>
    [Test]
    [Arguments("natural", PlanarFitMode.Natural)]
    [Arguments("periodic", PlanarFitMode.Periodic)]
    public async Task Should_interpolate_chord_length_bezier_spans(string name, PlanarFitMode mode)
    {
        var points = Array.ConvertAll(mode == PlanarFitMode.Periodic ? Periodic() : Natural(), p => new Point2d(p.X, p.Y));
        var spans = PlanarSplineFits.FitBezierSpans(points, mode);
        var native = (await CurvatureSampleReference.Read())[$"fit-planar-{name}"];
        await Assert.That(spans.Length).IsEqualTo(points.Length - 1);
        await Assert.That(spans.Length * 8).IsEqualTo(native.Length);
        for (var i = 0; i < spans.Length; i++)
        {
            var span = spans[i];
            await Assert.That(span.Start).IsEqualTo(points[i]);
            await Assert.That(span.End).IsEqualTo(points[i + 1]);
            await Assert.That(span.ChordWidth).IsEqualTo(points[i].DistanceTo(points[i + 1]));
            await Compare(span.Start, native, 8 * i);
            await Compare(span.FirstControl, native, 8 * i + 2);
            await Compare(span.SecondControl, native, 8 * i + 4);
            await Compare(span.End, native, 8 * i + 6);
            if (i > 0)
                await CompareJoin(spans[i - 1], span);
        }

        if (mode == PlanarFitMode.Periodic)
            await CompareJoin(spans[^1], spans[0]);
        else
        {
            await Assert.That(SecondAtStart(spans[0]).Length).IsLessThan(2e-13);
            await Assert.That(SecondAtEnd(spans[^1]).Length).IsLessThan(2e-13);
        }
    }

    /// <summary>Compares compact chord knots and the uncompressed fallback when the chord spacing collapses.</summary>
    [Test]
    [Arguments("natural-5", 5, PlanarFitMode.Natural)]
    [Arguments("periodic-6", 6, PlanarFitMode.Periodic)]
    [Arguments("fallback", 7, PlanarFitMode.Natural)]
    public async Task Should_match_exact_chunks_for_each_control_budget(string name, int limit, PlanarFitMode mode)
    {
        var samples = name == "fallback" ? new Coordinate2[] { new(1e9, 0), new(0, 0), new(0, 0), new(3, 2) }
            : mode == PlanarFitMode.Periodic ? Periodic() : Natural();
        var result = CurveOperations.FitPlanarSplines(samples, limit, mode);
        var native = (await CurvatureSampleReference.Read())[$"fit-planar-{name}"];
        await ComparePieces(result, native, limit);
        var pieces = Array.ConvertAll(result, UvCurveConverter.ToKernel);
        for (var i = 1; i < pieces.Length; i++)
            await Assert.That(pieces[i - 1].Evaluate(pieces[i - 1].DomainEnd).DistanceTo(pieces[i].Evaluate(0))).IsLessThan(1e-12);
        if (name == "fallback")
        {
            await Assert.That(pieces.Length).IsEqualTo(2);
            await Assert.That(pieces[0].DomainEnd).IsEqualTo(2d);
            await Assert.That(pieces[1].DomainEnd).IsEqualTo(1d);
        }
    }

    /// <summary>Verifies that projection follows source interpolation and preserves the fitted parameterization.</summary>
    [Test]
    public async Task Should_project_the_fit_without_refitting_projected_samples()
    {
        Frame3d.TryCreate(new(3, -2, 1), new(1, 0, 0), new(0, .8, .6), out var source);
        var target = Frame3d.Identity.Translate(new(1, -2, .5));
        var points = Periodic();
        var projected = CurveOperations.ProjectFitSpline(points, source, target, 6, PlanarFitMode.Periodic);
        await Assert.That(projected.LinearExtent).IsNull();
        var pieces = projected.Pieces.Select(p => p.Spline).ToArray();
        var native = (await CurvatureSampleReference.Read())["fit-planar-projected"];
        await ComparePieces(pieces, native, 6);
        var original = CurveOperations.FitPlanarSplines(points, 6, PlanarFitMode.Periodic);
        for (var i = 0; i < original.Length; i++)
        {
            var input = UvCurveConverter.ToKernel(original[i]);
            var output = UvCurveConverter.ToKernel(pieces[i]);
            foreach (var sample in new[] { 0d, .15, .6, .9, 1d })
            {
                var t = new ParameterInterval(input.DomainStart, input.DomainEnd).Evaluate(sample);
                await Assert.That(output.Evaluate(t).DistanceTo(target.DropToPlane(source.EvaluatePlane(input.Evaluate(t)))))
                    .IsLessThan(2e-13);
            }
        }
    }

    /// <summary>Compares the complete edge-on image of a retracing fit split into single spans.</summary>
    [Test]
    public async Task Should_merge_the_linear_extents_of_the_projected_pieces()
    {
        Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, -1), out var source);
        var fit = CurveOperations.ProjectFitSpline(Natural(), source, Frame3d.Identity, 4);
        var native = (await CurvatureSampleReference.Read())["fit-planar-edge-on"];
        await Assert.That(fit.Pieces.Length).IsEqualTo(5);
        var extent = fit.LinearExtent!.Value;
        var min = Math.Min(extent.Start.X, extent.End.X);
        var max = Math.Max(extent.Start.X, extent.End.X);
        await Assert.That(min).IsEqualTo(native[0]).Within(8e-10);
        await Assert.That(max).IsEqualTo(native[1]).Within(8e-10);
        await Assert.That(extent.Start.Y).IsEqualTo(native[2]);
        await Assert.That(extent.End.Y).IsEqualTo(native[3]);
        foreach (var piece in fit.Pieces)
        {
            var curve = UvCurveConverter.ToKernel(piece.Spline);
            for (var i = 0; i <= 16; i++)
            {
                var p = curve.Evaluate(i / 16d * curve.DomainEnd);
                await Assert.That(p.X).IsGreaterThanOrEqualTo(min);
                await Assert.That(p.X).IsLessThanOrEqualTo(max);
            }
        }
    }

    /// <summary>Checks the control budget and periodic input requirements.</summary>
    [Test]
    public async Task Should_refuse_open_or_singular_periodic_inputs()
    {
        var native = (await CurvatureSampleReference.Read())["fit-planar-invalid"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        await Assert.That(() => CurveOperations.FitPlanarSplines(Natural(), 8, PlanarFitMode.Periodic)).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.FitPlanarSplines([default, new(1, 0), new(1, 0), new(0, 1), default],
            8, PlanarFitMode.Periodic)).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.FitPlanarSplines(Natural(), 3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => CurveOperations.FitPlanarSplines([default], 8)).Throws<ArgumentException>();
    }

    /// <summary>Preserves the straight-line coefficients when normalizing the chord would underflow its shorter component.</summary>
    [Test]
    public async Task Should_fit_two_samples_with_very_different_coordinate_scales()
    {
        var span = PlanarSplineFits.FitBezierSpans([default, new(1e-300, 1e100)])[0];
        await Assert.That(span.FirstControl.X).IsEqualTo(1e-300 / 3).Within(1e-315);
        await Assert.That(span.SecondControl.X).IsEqualTo(2e-300 / 3).Within(1e-315);
    }

    private static async Task ComparePieces(UvCurveRecord[] pieces, double[] native, int limit)
    {
        await Assert.That(pieces.Length).IsEqualTo((int)native[0]);
        var offset = 1;
        foreach (var piece in pieces.Cast<SplineCurve2dRecord>())
        {
            var count = (int)native[offset++];
            await Assert.That(piece.Degree).IsEqualTo(3);
            await Assert.That(piece.Controls.Length).IsEqualTo(count);
            await Assert.That(piece.Controls.Length).IsLessThanOrEqualTo(limit);
            foreach (var knot in piece.Knots)
                await Assert.That(knot).IsEqualTo(native[offset++]).Within(2e-13);
            foreach (var point in piece.Controls)
            {
                await Compare(new(point.X, point.Y), native, offset);
                offset += 2;
            }
        }
        await Assert.That(offset).IsEqualTo(native.Length);
    }

    private static async Task Compare(Point2d point, double[] native, int offset)
    {
        await Assert.That(point.X).IsEqualTo(native[offset]).Within(2e-13 * Math.Max(1, Math.Abs(native[offset])));
        await Assert.That(point.Y).IsEqualTo(native[offset + 1]).Within(2e-13 * Math.Max(1, Math.Abs(native[offset + 1])));
    }

    private static async Task CompareJoin(PlanarFitSpan a, PlanarFitSpan b)
    {
        var left = a.End.OffsetFrom(a.SecondControl) * (3 / a.ChordWidth);
        var right = b.FirstControl.OffsetFrom(b.Start) * (3 / b.ChordWidth);
        await Assert.That((left - right).Length).IsLessThan(2e-13);
        await Assert.That((SecondAtEnd(a) - SecondAtStart(b)).Length).IsLessThan(2e-13);
    }

    private static Vector2d SecondAtStart(PlanarFitSpan span) =>
        (span.SecondControl.OffsetFrom(span.FirstControl) - span.FirstControl.OffsetFrom(span.Start)) *
        (6 / (span.ChordWidth * span.ChordWidth));

    private static Vector2d SecondAtEnd(PlanarFitSpan span) =>
        (span.End.OffsetFrom(span.SecondControl) - span.SecondControl.OffsetFrom(span.FirstControl)) *
        (6 / (span.ChordWidth * span.ChordWidth));
}
