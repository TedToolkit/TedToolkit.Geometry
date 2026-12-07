using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class UntrimFaceTests
{
    [Test]
    [Arguments("sheet-all", false, false, false, true)]
    [Arguments("sheet-selected", false, true, false, false)]
    [Arguments("sheet-outer-kept", false, true, true, true)]
    [Arguments("sheet-outer-all", false, false, true, true)]
    [Arguments("block-isolated", true, false, false, false)]
    [Arguments("block-outer-kept", true, true, true, false)]
    [Arguments("block-outer-all", true, false, true, false)]
    public async Task Should_match_native_plane_untrim_through_portable_records(string scenario, bool solid, bool select,
        bool outer, bool replace)
    {
        var native = (await CurvatureSampleReference.Read())[$"untrim-{scenario}"];
        var (source, face) = solid ? BoredBlock() : (PerforatedSheet(), new BrepFaceId(0));
        var prior = CountsAndArea(source);
        await CheckMetrics(source, native[5..]);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var holes = select && !outer ? new[] { FirstHoleEdge(source, face) } : [];
        var edited = select ? BrepOperations.UntrimFace(record, face, holes, outer, replace) :
            BrepOperations.UntrimFace(record, face, outer, replace);
        var sheet = BrepConverter.ToKernel(edited, validateTopology: true);
        await Assert.That(native[0]).IsEqualTo(0d);
        await CheckMetrics(sheet, native[1..5]);
        await Assert.That(sheet.GetFace(new(0)).FirstSideIsReversed).IsEqualTo(source.GetFace(face).FirstSideIsReversed);
        await Assert.That(sheet.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(CountsAndArea(source)).IsEqualTo(prior);
        await Assert.That(source.GetFace(face).Loops.Length).IsEqualTo(2);
        await Assert.That(sheet.GetFace(new(0)).Loops.Length).IsEqualTo(select && outer ? 2 : 1);
        if (solid)
            await Assert.That(sheet.Vertices.ToArray().All(vertex => Math.Abs(vertex.Point.Z - 10) <= 1e-10)).IsTrue();
    }

    [Test]
    [Arguments("sheet-empty-refused", false, 0, false)]
    [Arguments("sheet-outer-edge-refused", false, 1, false)]
    [Arguments("block-shared-refused", true, 0, true)]
    public async Task Should_refuse_empty_picks_outer_edges_and_shared_holes(string scenario, bool solid, int picks, bool replace)
    {
        var native = (await CurvatureSampleReference.Read())[$"untrim-{scenario}"];
        var (source, face) = solid ? BoredBlock() : (PerforatedSheet(), new BrepFaceId(0));
        var before = CountsAndArea(source);
        if (solid)
        {
            await Assert.That(native[0]).IsEqualTo(2d);
            await Assert.That(() => source.UntrimFace(face, replaceInBody: replace)).Throws<NotSupportedException>();
        }
        else
        {
            await Assert.That(native[0]).IsEqualTo(1d);
            var edges = picks == 0 ? Array.Empty<BrepEdgeId>() : [source.GetLoop(source.GetFace(face).Loops[0]).Edges[0].Edge];
            await Assert.That(() => source.UntrimFace(face, edges)).Throws<ArgumentException>();
        }
        await Assert.That(CountsAndArea(source)).IsEqualTo(before);
        await Assert.That(() => source.UntrimFace(new(source.Faces.Length))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.UntrimFace(face, [new(source.Edges.Length)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.UntrimFace(face, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_remove_the_native_quarter_cylinder_window_and_keep_its_trims()
    {
        var native = (await CurvatureSampleReference.Read())["untrim-cylinder-window"];
        var extrusion = new LinearExtrusionSurface3d(new Circle3d(Frame3d.Identity, 10), new(0, 0, 1));
        var surface = extrusion.ToMappedSplineForm(new(0, 0, Math.PI / 2, 20)).Spline;
        var rectangle = BrepPrimitives.CreateRectangularSplineSheet(surface, new CylinderFaceLabel(Frame3d.Identity, 10));
        var window = new Bounds2d(5.938512569004949 / (5 * Math.PI), 8, 9.769450698944013 / (5 * Math.PI), 12);
        Point2d[] corners = [window.Min, new(window.Min.X, window.Max.Y), window.Max, new(window.Max.X, window.Min.Y)];
        var vertices = rectangle.Vertices.ToArray().ToList();
        vertices.AddRange(corners.Select(uv => new BrepVertex(surface.Evaluate(uv.X, uv.Y))));
        var edges = rectangle.Edges.ToArray().ToList();
        var uses = new BrepEdgeUse[4];
        for (var i = 0; i < corners.Length; i++)
        {
            var next = (i + 1) % corners.Length;
            var a = corners[i];
            var b = corners[next];
            var alongV = a.X == b.X;
            var curve = alongV ? surface.CreateIsoCurveAtU(a.X, new ParameterInterval(a.Y, b.Y)) :
                surface.CreateIsoCurveAtV(a.Y, new ParameterInterval(a.X, b.X));
            if (alongV ? a.Y > b.Y : a.X > b.X)
                curve = curve.Reverse();
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var trim = new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)).ToBSplineCurve().Reparameterize(interval);
            uses[i] = new(new(edges.Count), false, trim);
            edges.Add(new(curve, interval, new(i + 4), new(next + 4)));
        }
        var source = AddHoles(rectangle, vertices, edges, [new(uses)]);
        await Assert.That(native[0]).IsEqualTo(0d);
        await CheckMetrics(source, native[5..]);
        var result = source.UntrimFace(new(0), replaceInBody: true);
        await CheckMetrics(result, native[1..5]);
        await Assert.That(result.GetFace(new(0)).SurfaceLabel is CylinderFaceLabel).IsTrue();
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        var mesh = BrepTessellator.TessellateAll(BrepConverter.ToRecord(result));
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(4);
    }

    [Test]
    public async Task Should_keep_unselected_holes_attributes_and_wires_in_the_body()
    {
        var source = PerforatedSheet(twoHoles: true);
        var unchanged = BrepTestTopology.AddExteriorComponent(source, [new(30, 0, 0), new(31, 0, 0)]);
        var hole = FirstHoleEdge(unchanged, new(0));
        var retained = unchanged.GetLoop(unchanged.GetFace(new(0)).Loops[2]).Edges[0].Edge;
        var decorated = unchanged.WithFaceMassAttribute(new(0), new(5, .25)).WithEdgeMassAttribute(retained, new(3, .1));
        var portable = BrepConverter.ToRecordWithRadialUses(decorated);
        var result = BrepConverter.ToKernel(BrepOperations.UntrimFace(portable, new(0), [hole, hole], replaceInBody: true), validateTopology: true);
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(result.GetFace(new(0)).Loops.Length).IsEqualTo(2);
        await Assert.That(result.GetFace(new(0)).MassAttribute).IsEqualTo(new BrepFaceMassAttribute(5, .25));
        var remaining = FirstHoleEdge(result, new(0));
        await Assert.That(result.GetEdge(remaining).MassAttribute).IsEqualTo(new BrepEdgeMassAttribute(3, .1));
        await Assert.That(result.GetRadialEdgeUses(remaining)[0].LoopIndex).IsEqualTo(1);
        await Assert.That(result.Shells.ToArray().Sum(shell => shell.WireEdges.Length)).IsEqualTo(1);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(400 - Math.PI).Within(2e-5);
    }

    [Test]
    public async Task Should_restore_a_freeform_face_to_its_full_nurbs_domain()
    {
        var source = BrepTestTopology.CreateTrimmedPatch();
        var result = source.UntrimFace(new(0), ReadOnlySpan<BrepEdgeId>.Empty, restoreOuterBoundary: true);
        var face = result.GetFace(new(0));
        await Assert.That(ReferenceEquals(face.NurbsForm, source.GetFace(new(0)).NurbsForm)).IsTrue();
        await Assert.That(face.Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        await Assert.That(result.GetSurfaceArea()).IsGreaterThan(source.GetSurfaceArea());
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        var loop = result.GetLoop(face.Loops[0]);
        foreach (var use in loop.Edges.ToArray())
        {
            var edge = result.GetEdge(use.Edge);
            var t = edge.Interval.Evaluate(.37);
            var uv = use.ParameterCurve.Evaluate(t);
            await Assert.That(edge.Curve.Evaluate(t).OffsetFrom(face.Surface.Evaluate(uv.X, uv.Y)).Length).IsLessThan(1e-13);
        }
    }

    private static Task CheckMetrics(Brep body, double[] expected) => CheckMetricsCore(CountsAndArea(body), expected);

    private static async Task CheckMetricsCore((int Faces, int Edges, int Vertices, double Area) actual, double[] expected)
    {
        await Assert.That(actual.Faces).IsEqualTo((int)expected[0]);
        await Assert.That(actual.Edges).IsEqualTo((int)expected[1]);
        await Assert.That(actual.Vertices).IsEqualTo((int)expected[2]);
        await Assert.That(actual.Area).IsEqualTo(expected[3]).Within(3e-6);
    }

    private static (int Faces, int Edges, int Vertices, double Area) CountsAndArea(Brep body) =>
        (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.GetSurfaceArea(1e-8));

    private static BrepEdgeId FirstHoleEdge(Brep body, BrepFaceId face) => body.GetLoop(body.GetFace(face).Loops[1]).Edges[0].Edge;

    private static (Brep Body, BrepFaceId Top) BoredBlock()
    {
        var sheet = PerforatedSheet();
        var curves = sheet.Edges.ToArray().Select(edge => edge.Curve is BSplineCurve spline ? spline :
            ((LineSegment3d)edge.Curve).ToBSplineCurve()).ToArray();
        var block = BrepPrimitives.CreateLinearSweep(curves, new(0, 0, 1), 10);
        var top = Array.FindIndex(block.Faces.ToArray(), face => face.Loops.Length == 2 &&
            Math.Abs(face.Surface.Evaluate(face.Surface.DomainU.Start, face.Surface.DomainV.Start).Z - 10) < 1e-12);
        return (block, new(top));
    }

    private static Brep PerforatedSheet(bool twoHoles = false)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var rectangle = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 20, 20));
        var vertices = rectangle.Vertices.ToArray().ToList();
        var edges = rectangle.Edges.ToArray().ToList();
        var holes = new List<BrepLoop>();
        AddHole(10, 10, 4);
        if (twoHoles)
            AddHole(3, 3, 1);
        return AddHoles(rectangle, vertices, edges, holes);

        void AddHole(double x, double y, double radius)
        {
            var circle = new Circle3d(Frame3d.Identity.Translate(new(x, y, 0)), radius);
            var spline = new CircularArc3d(circle, 0, Math.Tau).ToBSplineCurve().Reverse();
            var vertex = new BrepVertexId(vertices.Count);
            vertices.Add(new(spline.Evaluate(0)));
            holes.Add(new(new BrepEdgeUse[] { new(new(edges.Count), false, spline) }));
            edges.Add(new(spline, new(0, 1), vertex, vertex));
        }
    }

    private static Brep AddHoles(Brep rectangle, List<BrepVertex> vertices, List<BrepEdge> edges, List<BrepLoop> holes)
    {
        var loops = new[] { rectangle.GetLoop(new(0)) }.Concat(holes).ToArray();
        var face = rectangle.GetFace(new(0)).WithLoops(Enumerable.Range(0, loops.Length).Select(i => new BrepLoopId(i)).ToArray());
        return new(vertices.ToArray(), edges.ToArray(), loops, [face], rectangle.Shells.ToArray(), rectangle.Regions.ToArray());
    }
}
