using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceFullBreakTests
{
    private static readonly double[] BreakKnots = [0, 0, .5, .5, 1, 1];
    private static readonly double[] LinearKnots = [0, 0, 1, 1];

    /// <summary>Matches the native full knot break's distinct owning sides without relaxing existing constructors.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_independent_limits_at_a_full_interior_knot(bool swap)
    {
        var points = CreatePoints();
        await Assert.That(() => new BSplineSurface(1, 1, points, BreakKnots, LinearKnots)).Throws<ArgumentException>();
        await Assert.That(() => BSplineSurface.CreateUnclamped(1, 1, points, BreakKnots, LinearKnots)).Throws<ArgumentException>();

        var surface = ReadSurface(swap);
        var u = swap ? .25 : .5;
        var v = swap ? .5 : .25;
        var left = surface.EvaluateWithDerivatives(u, v,
            swap ? SplineKnotSide.Right : SplineKnotSide.Left, swap ? SplineKnotSide.Left : SplineKnotSide.Right);
        var right = surface.EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);
        await Assert.That(left.Point).IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(right.Point).IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(surface.Evaluate(u, v)).IsEqualTo(right.Point);
        await Assert.That(swap ? left.DerivativeV : left.DerivativeU).IsEqualTo(new Vector3d(2, 0, 0));
        await Assert.That(swap ? right.DerivativeV : right.DerivativeU).IsEqualTo(new Vector3d(2, 0, 0));

        var (before, after) = swap ? surface.SplitV(.5) : surface.SplitU(.5);
        var leftDomain = swap ? new Bounds2d(0, 0, 1, .5) : new Bounds2d(0, 0, .5, 1);
        var rightDomain = swap ? new Bounds2d(0, .5, 1, 1) : new Bounds2d(.5, 0, 1, 1);
        await Assert.That(before.ActiveSurfaceBounds).IsEqualTo(leftDomain);
        await Assert.That(after.ActiveSurfaceBounds).IsEqualTo(rightDomain);
        await Assert.That(before.Evaluate(u, v)).IsEqualTo(left.Point);
        await Assert.That(after.Evaluate(u, v)).IsEqualTo(right.Point);
        await Assert.That(surface.Extract(leftDomain).Evaluate(u, v)).IsEqualTo(left.Point);
        await Assert.That(surface.Extract(rightDomain).Evaluate(u, v)).IsEqualTo(right.Point);
        await Assert.That(before.HasInteriorBreaks).IsFalse();
        await Assert.That(after.HasInteriorBreaks).IsFalse();
        var crossing = surface.Extract(swap ? new(0, .25, 1, .75) : new(.25, 0, .75, 1));
        await Assert.That(crossing.HasInteriorBreaks).IsTrue();
        await Assert.That(crossing.EvaluateWithDerivatives(u, v,
            swap ? SplineKnotSide.Right : SplineKnotSide.Left, swap ? SplineKnotSide.Left : SplineKnotSide.Right).Point)
            .IsEqualTo(left.Point);
        await Assert.That(crossing.Evaluate(u, v)).IsEqualTo(right.Point);

        var grid = surface.DecomposeToBezierPatches();
        await Assert.That(grid.GetLength(0)).IsEqualTo(swap ? 1 : 2);
        await Assert.That(grid.GetLength(1)).IsEqualTo(swap ? 2 : 1);
        await Assert.That(grid[0, 0].Evaluate(u, v)).IsEqualTo(left.Point);
        await Assert.That((swap ? grid[0, 1] : grid[1, 0]).Evaluate(u, v)).IsEqualTo(right.Point);

        // The public SSI preparation keeps the original clock and one cell for each owning span.
        var prepared = SurfaceIntersections.PrepareSplineIntersectionPatch(surface);
        await Assert.That(prepared.Pieces.Length).IsEqualTo(2);
        await Assert.That(prepared.Pieces.Span[0].Surface.Evaluate(u, v)).IsEqualTo(left.Point);
        await Assert.That(prepared.Pieces.Span[1].Surface.Evaluate(u, v)).IsEqualTo(right.Point);
        await Assert.That(swap ? prepared.Pieces.Span[0].ContinuesAfterV : prepared.Pieces.Span[0].ContinuesAfterU).IsTrue();
        await Assert.That(swap ? prepared.Pieces.Span[1].ContinuesAfterV : prepared.Pieces.Span[1].ContinuesAfterU).IsFalse();
    }

    [Test]
    public async Task Should_preserve_the_break_through_refinement_and_isocurves()
    {
        var source = ReadSurface(false);
        var refined = source.InsertKnotsU([.25, .75]).InsertKnotV(.5);
        await Assert.That(refined.HasInteriorBreaks).IsTrue();
        var grid = refined.DecomposeToBezierPatches();
        await Assert.That(grid.GetLength(0)).IsEqualTo(4);
        await Assert.That(grid.GetLength(1)).IsEqualTo(2);
        await Assert.That(grid[1, 0].Evaluate(.5, .25)).IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(grid[2, 0].Evaluate(.5, .25)).IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(grid[1, 1].Evaluate(.5, .75)).IsEqualTo(new Point3d(2, .75, 0));
        await Assert.That(grid[2, 1].Evaluate(.5, .75)).IsEqualTo(new Point3d(7, .75, 0));

        var iso = refined.CreateIsoCurveAtV(.25);
        await Assert.That(iso.EvaluateWithDerivative(.5, SplineKnotSide.Left).Point).IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(iso.EvaluateWithDerivative(.5, SplineKnotSide.Right).Point).IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(refined.CreateIsoCurveAtU(.5).Evaluate(.25)).IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(() => refined.InsertKnotU(.5)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_rational_weights_on_both_sides_and_reject_nonpositive_weights()
    {
        double[] weights = [2, 2, 3, 3, 5, 5, 7, 7];
        var source = BSplineSurface.FromControlNet(1, 1, CreatePoints(), BreakKnots, LinearKnots, weights);
        var (before, after) = source.SplitU(.5);
        await Assert.That(before.Weights.SequenceEqual(weights.AsSpan(0, 4))).IsTrue();
        await Assert.That(after.Weights.SequenceEqual(weights.AsSpan(4))).IsTrue();
        await Assert.That(before.Evaluate(.5, .25)).IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(after.Evaluate(.5, .25)).IsEqualTo(new Point3d(7, .25, 0));
        weights[2] = 0;
        await Assert.That(() => BSplineSurface.FromControlNet(1, 1, CreatePoints(), BreakKnots, LinearKnots, weights))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_retain_both_owning_limits_through_record_and_chart_edits()
    {
        var source = ReadSurface(false);
        var record = (SplineSurfaceRecord)SurfaceConverter.ToRecord(source);
        record.ValidateStructure();
        var roundTrip = (BSplineSurface)SurfaceConverter.ToKernel(record);
        await Assert.That(roundTrip.HasInteriorBreaks).IsTrue();
        await Assert.That(roundTrip.KnotsU.SequenceEqual(BreakKnots)).IsTrue();
        await Assert.That(roundTrip.ControlPoints.SequenceEqual(source.ControlPoints)).IsTrue();

        var reversed = roundTrip.ReverseU();
        await Assert.That(reversed.EvaluateWithDerivatives(.5, .25, SplineKnotSide.Left, SplineKnotSide.Right).Point)
            .IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(reversed.Evaluate(.5, .25)).IsEqualTo(new Point3d(2, .25, 0));
        var mapped = roundTrip.Reparameterize(new(2, 4, 6, 8));
        await Assert.That(mapped.EvaluateWithDerivatives(4, 5, SplineKnotSide.Left, SplineKnotSide.Right).Point)
            .IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(mapped.Evaluate(4, 5)).IsEqualTo(new Point3d(7, .25, 0));
        var translated = mapped.Transform(Transform3d.Identity.Translate(new(10, 20, 30)));
        await Assert.That(translated.EvaluateWithDerivatives(4, 5, SplineKnotSide.Left, SplineKnotSide.Right).Point)
            .IsEqualTo(new Point3d(12, 20.25, 30));
        await Assert.That(translated.Evaluate(4, 5)).IsEqualTo(new Point3d(17, 20.25, 30));
    }

    [Test]
    public async Task Should_refuse_a_full_break_as_an_unsplit_topological_face()
    {
        var source = ReadSurface(false);
        await Assert.That(() => BrepPrimitives.CreateSurfaceSheet(source)).Throws<NotSupportedException>();
        await Assert.That(() => new BrepFace(source, [])).Throws<ArgumentException>();
        // Both continuous sides can be used individually as an ordinary sheet.
        var left = BrepPrimitives.CreateSurfaceSheet(source.Extract(new(0, 0, .5, 1)));
        var right = BrepPrimitives.CreateSurfaceSheet(source.Extract(new(.5, 0, 1, 1)));
        await Assert.That(left.Faces.Length).IsEqualTo(1);
        await Assert.That(right.Faces.Length).IsEqualTo(1);
        var record = BrepConverter.ToRecord(left);
        var face = record.Faces[0] with { Surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(source), Plane = null };
        await Assert.That(() => BrepConverter.ToKernel(record with { Faces = [face] })).Throws<ArgumentException>();
    }

    private static Point3d[] CreatePoints() => [new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0),
        new(7, 0, 0), new(7, 1, 0), new(8, 0, 0), new(8, 1, 0)];

    private static BSplineSurface ReadSurface(bool swap)
    {
        var source = BSplineSurface.FromControlNet(1, 1, CreatePoints(), BreakKnots, LinearKnots);
        return swap ? source.SwapUV() : source;
    }
}
