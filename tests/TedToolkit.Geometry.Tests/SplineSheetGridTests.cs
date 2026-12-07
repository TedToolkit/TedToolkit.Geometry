using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSheetGridTests
{
    private const double Tolerance = 1e-7;
    private static readonly double[] Linear = [0, 0, 1, 1];

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_split_and_rejoin_the_pinned_polynomial_grids(bool crease)
    {
        var surface = crease ? Crease() : Flat();
        double[] u = crease ? [.25, .75] : [.25, .5, .75];
        double[] v = crease ? [.5] : [.25, .75];
        var portable = (SplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
        var record = BrepOperations.CreateSplineSheetGrid(portable, u, v, Tolerance);
        var body = BrepConverter.ToKernel(record);
        var fixture = crease ? "crease" : "flat";
        var reference = await CurvatureSampleReference.Read();
        var usable = BrepOperations.TryReadSplineSheetGrid(record, out var grid);
        await Assert.That(usable).IsTrue();
        await SurfaceControlNetEditTests.CheckValues(Encode(grid!.Surface), reference[$"sheet-grid-{fixture}-net"], 3e-12);
        await SurfaceControlNetEditTests.CheckValues(
            grid.Cells.SelectMany(cell => new[] { cell.Domain.Min.X, cell.Domain.Min.Y, cell.Domain.Max.X, cell.Domain.Max.Y }).ToArray(),
            reference[$"sheet-grid-{fixture}-boxes"], 0);
        await SurfaceControlNetEditTests.CheckValues(Topology(body), reference[$"sheet-grid-{fixture}-topology"], 0);
        await Assert.That(grid.UCuts.AsSpan().SequenceEqual(u)).IsTrue();
        await Assert.That(grid.VCuts.AsSpan().SequenceEqual(v)).IsTrue();
        await Assert.That(grid.Cells.Select(cell => cell.Face.Index).SequenceEqual(Enumerable.Range(0, body.Faces.Length))).IsTrue();
        if (crease)
        {
            var middle = body.Faces[2].NurbsForm;
            await Assert.That(middle.KnotsU.Contains(.5)).IsTrue();
            await Assert.That(grid.UCuts.Contains(.5)).IsFalse();
        }
        await CheckLifts(body);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_periodic_seams_and_singular_poles_after_splitting_rational_surfaces(bool torus)
    {
        var original = torus ? BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 3) : BrepPrimitives.CreateSphere(Frame3d.Identity, 5);
        var surface = original.Faces[0].NurbsForm;
        var native = await CurvatureSampleReference.Read();
        var fixture = torus ? "torus" : "sphere";
        var body = BrepConverter.ToKernel(BrepOperations.CreateSplineSheetGrid((SplineSurfaceRecord)SurfaceConverter.ToRecord(surface),
            [.5], [.5], Tolerance));
        await SurfaceControlNetEditTests.CheckValues(Topology(body), native[$"sheet-grid-{fixture}-topology"], 0);
        await Assert.That(body.TryReadSplineSheetGrid(out var rejoined)).IsEqualTo(native[$"sheet-grid-{fixture}-joined"][0] == 1);
        await Assert.That(body.Loops.ToArray().Sum(loop => loop.TrimCount - loop.Edges.Length)).IsEqualTo(torus ? 0 : 4);
        if (rejoined is not null)
        {
            var largest = 0d;
            for (var i = 0; i <= 12; i++)
                for (var j = 0; j <= 12; j++)
                    largest = Math.Max(largest, rejoined.Surface.Evaluate(i / 12d, j / 12d).OffsetFrom(
                        surface.Evaluate(i / 12d, j / 12d)).Length);
            await Assert.That(largest).IsLessThan(3e-12);
        }
        await CheckLifts(body);
    }

    [Test]
    public async Task Should_read_an_unordered_grid_and_refuse_incompatible_cells_and_cuts()
    {
        var source = Crease();
        var original = BrepPrimitives.CreateSplineSheetGrid(source, [.5], [.5], Tolerance);
        var count = original.Faces.Length;
        var reversed = new Brep(original.Vertices.ToArray(), original.Edges.ToArray(), original.Loops.ToArray(),
            [.. original.Faces.ToArray().Reverse()], original.Shells.ToArray().Select(shell => new BrepShell(shell.Region,
                shell.Faces.ToArray().Select(use => use with { Face = new(count - use.Face.Index - 1) }).ToArray(),
                shell.WireEdges.ToArray(), shell.Vertex)).ToArray(), original.Regions.ToArray(), original.Tolerance);
        await Assert.That(reversed.TryReadSplineSheetGrid(out var grid)).IsTrue();
        await Assert.That(grid!.Cells[0].Face).IsEqualTo(new BrepFaceId(count - 1));
        var parts = source.SplitU(.5);
        var lifted = parts.Upper.ControlPoints.ToArray().Select(point => point with { Z = point.Z + 1 }).ToArray();
        var shifted = new BSplineSurface(1, 1, lifted, parts.Upper.KnotsU, parts.Upper.KnotsV);
        var disjoint = BrepStitcher.IntoShell([BrepPrimitives.CreateSplineSheetGrid(parts.Lower, [], []),
            BrepPrimitives.CreateSplineSheetGrid(shifted, [], [])], Tolerance).Body;
        await Assert.That(disjoint.TryReadSplineSheetGrid(out _)).IsFalse();
        var rejection = (await CurvatureSampleReference.Read())["sheet-grid-refusals"];
        await SurfaceControlNetEditTests.CheckValues(rejection, [1, 1, 1, 1], 0);
        await Assert.That(() => BrepPrimitives.CreateSplineSheetGrid(source, [.75, .25], [])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepPrimitives.CreateSplineSheetGrid(source, [], [0])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepPrimitives.CreateSplineSheetGrid(source, [], [.5, .5])).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckLifts(Brep body)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = body.GetEdge(id);
            foreach (var use in body.GetRadialEdgeUses(id).ToArray())
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var enclosed = edge.Curve.TryBoundLiftGap(trim.ParameterCurve, face.NurbsForm, out var gap,
                    edge.Interval, sufficientBound: Tolerance);
                await Assert.That(enclosed).IsTrue();
                await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
            }
        }
    }

    private static BSplineSurface Crease() =>
        new(1, 1, [new(0, 0, 0), new(0, 4, 0), new(5, 0, 0), new(5, 4, 0), new(5, 0, 5), new(5, 4, 5)],
            [0, 0, .5, 1, 1], Linear);

    private static BSplineSurface Flat() => new(1, 1, [new(0, 0, 0), new(0, 4, 0), new(8, 0, 4), new(8, 4, 4)], Linear, Linear);

    private static double[] Topology(Brep body)
    {
        var uses = Enumerable.Range(0, body.Edges.Length).Select(i => body.GetRadialEdgeUses(new(i)).Length).ToArray();
        return [body.Faces.Length, body.Edges.Length, body.Vertices.Length, uses.Count(n => n == 1), uses.Count(n => n == 2)];
    }

    private static double[] Encode(BSplineSurface surface) =>
        [surface.DegreeU, surface.DegreeV, surface.KnotsU.Length, surface.KnotsV.Length, .. surface.KnotsU, .. surface.KnotsV,
            .. surface.ControlPoints.ToArray().SelectMany(p => new[] { p.X, p.Y, p.Z })];
}
