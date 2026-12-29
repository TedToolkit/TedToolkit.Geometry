namespace TedToolkit.Geometry.Tests;

internal sealed class SharedSplineCellParityTests
{
    private const double Station = 3d * (1L << 49);
    private const double Cut = .25;
    private static readonly PlanarSurface3d Plane = new(new(Station, 0, 0), new(0, 1, 0), new(0, 0, 1));

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_refuse_a_rounded_zero_edge_despite_a_real_crossing_in_the_same_cell(bool swap, bool tangent)
    {
        // In the clipped clock s=t/.25, the nominal x−Station is (1−s)^m ((m+2)s−1).
        // The authored Bernstein controls are [-1,1,1/64] or [-1,1,1/64,3/64].
        // Each has exactly one sign change, so only the interior crossing survives.
        var piece = Clip(swap, tangent, exact: false);
        var rounded = new SplineIntersectionBezierPiece(piece.Surface, false, false);
        await Assert.That(rounded.TryTraceImplicitCell(Plane, 1e-6, out var nominal)).IsTrue();
        await CheckBothBranches(nominal!, swap, tangent);

        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var unresolved)).IsFalse();
        await Assert.That(unresolved).IsNull();

        // The accepted contact band is a model distance. It reaches the entire original edge here.
        await Assert.That(piece.TryTraceImplicitCell(Plane, .05, out var near)).IsTrue();
        await CheckBothBranches(near!, swap, tangent);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_keep_the_authored_zero_edge_and_its_intersecting_support_section(bool swap, bool tangent)
    {
        var piece = Clip(swap, tangent, exact: true);
        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var trace)).IsTrue();
        await CheckBothBranches(trace!, swap, tangent);
    }

    private static async Task CheckBothBranches(SplineImplicitCellTrace trace, bool swap, bool tangent)
    {
        await Assert.That(trace.Sections.Length).IsEqualTo(2);
        var sections = trace.Sections.ToArray().OrderBy(StationOf).ToArray();
        await Assert.That(sections[0].IsTangent).IsFalse();
        await Assert.That(Math.Abs(StationOf(sections[0]) - Cut / (tangent ? 4 : 3))).IsLessThan(1e-9);
        await Assert.That(StationOf(sections[1])).IsEqualTo(Cut);
        await Assert.That(sections[1].IsTangent).IsEqualTo(tangent);

        double StationOf(SplineImplicitSection section)
        {
            var uv = section.Evaluate(section.SweepInterval.Midpoint);
            return swap ? uv.Y : uv.X;
        }
    }

    private static SplineIntersectionBezierPiece Clip(bool swap, bool tangent, bool exact)
    {
        // The lattice at Station has spacing .25. Two rounds of world-coordinate knot
        // insertion hide the authored 1/64; a third hides the endpoint gap of 3/64.
        var offsets = new List<double> { -1, 7, exact ? -33 : -32.75 };
        if (tangent)
            offsets.Add(exact ? 135 : 135.75);
        var points = new List<HomogeneousPoint3d>();
        for (var i = 0; i < offsets.Count; i++)
        {
            points.Add(new(new(Station + offsets[i], i, 0), 1));
            points.Add(new(new(Station + offsets[i], i, 1), 1));
        }
        double[] knots = tangent ? [0, 0, 0, 0, 1, 1, 1, 1] : [0, 0, 0, 1, 1, 1];
        var source = new HomogeneousBSplineSurface(offsets.Count - 1, 1, points.ToArray(), knots, [0, 0, 1, 1]);
        var domain = swap ? new Bounds2d(0, 0, 1, Cut) : new Bounds2d(0, 0, Cut, 1);
        return SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(swap ? source.SwapUV() : source, domain)
            .Pieces.Span[0];
    }
}
