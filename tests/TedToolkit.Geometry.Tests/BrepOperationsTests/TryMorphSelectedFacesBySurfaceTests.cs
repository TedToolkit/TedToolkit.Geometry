using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryMorphSelectedFacesBySurfaceTests
{
    private static readonly BrepFaceId Upper = new(1);
    private static readonly Transform3d QuarterTurn = new(default, new(1, 0, 0), new(0, 0, 1), new(0, -1, 0));

    /// <summary>Moves only the selected panel through a quarter turn while retaining the hinge and its occurrences.</summary>
    [Test]
    public async Task Should_fold_only_the_selected_panel_about_a_fixed_shared_edge()
    {
        var sheet = TwoPanels();
        var body = WithRawKeptCarrier(BrepConverter.ToRecordWithRadialUses(sheet), out var keptCarrier);
        var basis = ReferenceBox();
        var control = BrepConverter.ToRecord(basis.Transform(QuarterTurn));
        var baseRecord = BrepConverter.ToRecord(basis);
        var before = JsonSerializer.Serialize(body);

        await Assert.That(BrepOperations.TryMorphBySurface(body, baseRecord, Upper, control, Upper,
            [Upper, Upper], out var result)).IsTrue();

        var record = result!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((2, 7, 6));
        await Assert.That(record.Tolerance == Brep.DefaultTolerance).IsTrue();
        await Assert.That(ReferenceEquals(record.Edges[keptCarrier], body.Edges[keptCarrier])).IsTrue();
        await Assert.That(record.Edges[keptCarrier].Curve is CurveOnSurfaceRecord).IsTrue();
        await Assert.That(ReferenceEquals(record.Faces[0], body.Faces[0])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record.Faces[0])).IsEqualTo(JsonSerializer.Serialize(body.Faces[0]));
        await Assert.That(JsonSerializer.Serialize(record.Loops)).IsEqualTo(JsonSerializer.Serialize(body.Loops));
        await Assert.That(JsonSerializer.Serialize(record.Shells)).IsEqualTo(JsonSerializer.Serialize(body.Shells));
        await Assert.That(JsonSerializer.Serialize(record.Regions)).IsEqualTo(JsonSerializer.Serialize(body.Regions));
        var hinged = SharedEdge(body);
        await Assert.That(JsonSerializer.Serialize(record.Edges[hinged])).IsEqualTo(JsonSerializer.Serialize(body.Edges[hinged]));

        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.CheckTopology().Length).IsEqualTo(0);
        for (var i = 0; i < record.Vertices.Length; i++)
        {
            var point = sheet.Vertices[i].Point;
            var expected = point.Y > 0 ? new Point3d(point.X, 0, point.Y) : point;
            await Assert.That(rebuilt.Vertices[i].Point).IsEqualTo(expected);
        }
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var uses = body.Edges[i].Uses!.Value;
            await Assert.That(record.Edges[i].Uses!.Value.SequenceEqual(uses)).IsTrue();
            if (uses.Any(use => use.Face == 0))
            {
                await Assert.That(JsonSerializer.Serialize(record.Edges[i])).IsEqualTo(JsonSerializer.Serialize(body.Edges[i]));
                continue;
            }
            var original = sheet.Edges[i];
            var midpoint = original.Curve.Evaluate(original.Interval.Midpoint);
            var moved = rebuilt.Edges[i];
            await Assert.That(moved.Curve.Evaluate(moved.Interval.Midpoint)).IsEqualTo(new Point3d(midpoint.X, 0, midpoint.Y));
        }

        await Assert.That(rebuilt.GetFace(new(0)).Surface.Evaluate(1, -.5)).IsEqualTo(new Point3d(1, -.5, 0));
        await Assert.That(rebuilt.GetFace(Upper).Surface.Evaluate(1, .5)).IsEqualTo(new Point3d(1, 0, .5));
        await Assert.That(rebuilt.TryBoundEdgeTrimGap(new(hinged), 1e-9, out _)).IsTrue();
        await Assert.That(rebuilt.GetSurfaceArea()).IsEqualTo(4).Within(1e-9);
        await Assert.That(JsonSerializer.Serialize(body)).IsEqualTo(before);
    }

    /// <summary>Refuses a selected edge endpoint outside the affine projection region even when its face net fits.</summary>
    [Test]
    public async Task Should_check_a_protruding_vertex_and_edge_endpoint_before_folding()
    {
        var body = BrepConverter.ToRecordWithRadialUses(TwoPanels());
        var vertex = Enumerable.Range(0, body.Vertices.Length).Single(i => body.Vertices[i].Point == new Coordinate3(2, 1, 0));
        var protruding = body.Vertices[vertex] with { Point = new(2 + 4e-6, 1, 0) };
        var edges = body.Edges.ToBuilder();
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = edges[i];
            if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            var curve = (SplineCurveRecord)edge.Curve;
            var index = edge.StartVertex == vertex ? 0 : curve.Controls.Length - 1;
            edges[i] = edge with { Curve = curve with { Controls = curve.Controls.SetItem(index, protruding.Point) } };
        }
        var withProtrusion = body with { Vertices = body.Vertices.SetItem(vertex, protruding), Edges = edges.ToImmutable() };
        withProtrusion.ValidateTopology(requireMatchingTrimParameters: true);
        var wide = ReferenceBox();
        var narrow = ReferenceBox(6 + 2e-6);
        var wideBase = BrepConverter.ToRecord(wide);
        var wideControl = BrepConverter.ToRecord(wide.Transform(QuarterTurn));
        var narrowBase = BrepConverter.ToRecord(narrow);
        var narrowControl = BrepConverter.ToRecord(narrow.Transform(QuarterTurn));

        await Assert.That(BrepOperations.TryMorphBySurface(body, narrowBase, Upper, narrowControl, Upper, [Upper], out _)).IsTrue();
        await Assert.That(BrepOperations.TryMorphBySurface(withProtrusion, wideBase, Upper, wideControl, Upper, [Upper], out _)).IsTrue();
        await Assert.That(BrepOperations.TryMorphBySurface(withProtrusion, narrowBase, Upper, narrowControl, Upper, [Upper], out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Rejects a three-use hinge in an otherwise structurally valid open region.</summary>
    [Test]
    public async Task Should_refuse_a_nonmanifold_hinge_with_three_distinct_panels()
    {
        var sheet = TwoPanels();
        var body = BrepConverter.ToRecordWithRadialUses(sheet);
        var hinge = SharedEdge(body);
        var third = BrepConverter.ToRecord(sheet.Transform(QuarterTurn));
        var nonmanifold = WithThirdPanel(body, third, hinge);
        nonmanifold.ValidateTopology(requireMatchingTrimParameters: true);
        var kernel = BrepConverter.ToKernel(nonmanifold, validateTopology: true);
        await Assert.That(kernel.GetRadialEdgeUses(new(hinge)).Length).IsEqualTo(3);
        await Assert.That(kernel.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(kernel.IsSheet).IsFalse();
        var basis = ReferenceBox();
        var control = BrepConverter.ToRecord(basis.Transform(QuarterTurn));

        await Assert.That(BrepOperations.TryMorphBySurface(nonmanifold, BrepConverter.ToRecord(basis), Upper,
            control, Upper, [Upper], out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Returns the exact input record for a verified identity, including its kept curve and tolerance.</summary>
    [Test]
    public async Task Should_return_the_original_portable_record_for_a_selected_identity()
    {
        var body = WithRawKeptCarrier(BrepConverter.ToRecordWithRadialUses(TwoPanels()), out var keptCarrier);
        var basis = ReferenceBox();
        var control = BrepConverter.ToRecord(basis.Transform(QuarterTurn));
        var before = JsonSerializer.Serialize(body);

        await Assert.That(BrepOperations.TryMorphBySurface(body, BrepConverter.ToRecord(basis), Upper, control, Upper,
            [Upper], out var result, new(Scale: 0))).IsTrue();
        await Assert.That(ReferenceEquals(body, result)).IsTrue();
        var record = result!;
        await Assert.That(record.Tolerance == Brep.DefaultTolerance).IsTrue();
        await Assert.That(record.Edges[keptCarrier].Curve is CurveOnSurfaceRecord).IsTrue();
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(before);
    }

    /// <summary>Refuses a moving hinge, a reflection, a carrier without the straight-edge certificate or a solid subset.</summary>
    [Test]
    [Arguments("move")]
    [Arguments("reflect")]
    [Arguments("spline")]
    [Arguments("solid")]
    public async Task Should_refuse_a_proper_subset_outside_the_fixed_affine_sheet_contract(string reason)
    {
        var basis = ReferenceBox();
        var baseRecord = BrepConverter.ToRecord(basis);
        var sheet = TwoPanels();
        var body = BrepConverter.ToRecordWithRadialUses(reason == "solid" ? basis : sheet);
        var controlBody = reason == "reflect" ? basis.Scale(new(1, -1, 1)) : basis.Transform(QuarterTurn);
        if (reason == "move")
            controlBody = controlBody.Translate(new(0, 0, .25));
        if (reason == "spline")
        {
            var id = SharedEdge(body);
            var edge = body.Edges[id];
            var line = (SplineCurveRecord)edge.Curve;
            var middle = new Coordinate3(1, 0, 0);
            var spline = line with
            {
                Degree = 2,
                Controls = [line.Controls[0], middle, line.Controls[1]],
                Knots = [edge.Start, edge.Start, edge.Start, edge.End, edge.End, edge.End],
            };
            body = body with { Edges = body.Edges.SetItem(id, edge with { Curve = spline }) };
            body.ValidateTopology(requireMatchingTrimParameters: true);
        }
        var control = BrepConverter.ToRecord(controlBody);
        var before = JsonSerializer.Serialize(body);

        await Assert.That(BrepOperations.TryMorphBySurface(body, baseRecord, Upper, control, Upper, [Upper], out var result)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(body)).IsEqualTo(before);
    }

    /// <summary>Routes an empty or complete selection through the existing whole-target operation.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_whole_target_contract_for_empty_and_complete_selections(bool complete)
    {
        var body = BrepConverter.ToRecordWithRadialUses(TwoPanels());
        var basis = ReferenceBox();
        var baseRecord = BrepConverter.ToRecord(basis);
        var control = BrepConverter.ToRecord(basis.Transform(QuarterTurn));
        BrepFaceId[] selected = complete ? [Upper, new(0), Upper] : [];

        await Assert.That(BrepOperations.TryMorphBySurface(body, baseRecord, Upper, control, Upper, out var expected)).IsTrue();
        await Assert.That(BrepOperations.TryMorphBySurface(body, baseRecord, Upper, control, Upper, selected, out var result)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(expected));
    }

    /// <summary>Validates a later face ID even when the earlier IDs already cover the entire target.</summary>
    [Test]
    public async Task Should_reject_an_invalid_target_face_id_before_morphing()
    {
        var basis = BrepConverter.ToRecord(ReferenceBox());
        var body = BrepConverter.ToRecord(TwoPanels());

        await Assert.That(() => BrepOperations.TryMorphBySurface(body, basis, Upper, basis, Upper,
            [new(0), Upper, new(2)], out _)).Throws<ArgumentOutOfRangeException>();
    }

    private static int SharedEdge(BrepRecord body) =>
        Enumerable.Range(0, body.Edges.Length).Single(i => body.Edges[i].Uses is { Length: 2 });

    private static BrepRecord WithRawKeptCarrier(BrepRecord body, out int edgeIndex)
    {
        var keptIndex = Enumerable.Range(0, body.Edges.Length).First(i => body.Edges[i].Uses is { Length: 1 } uses && uses[0].Face == 0);
        var edge = body.Edges[keptIndex];
        var face = body.Faces[0];
        var loop = body.Loops[face.Loops.Single()];
        var trace = new CurveOnSurfaceRecord(face.Surface!, (SplineCurveRecord)loop.Trims.Single(trim => trim.Edge == keptIndex).ParameterCurve,
            new(0, -1, 2, 0), UseStoredUv: true);
        edgeIndex = keptIndex;
        return body with { Edges = body.Edges.SetItem(keptIndex, edge with { Curve = trace }), Tolerance = Brep.DefaultTolerance };
    }

    private static BrepRecord WithThirdPanel(BrepRecord body, BrepRecord third, int hinge)
    {
        var hingeEdge = body.Edges[hinge];
        var start = hingeEdge.StartVertex!.Value;
        var end = hingeEdge.EndVertex!.Value;
        var vertices = body.Vertices.ToBuilder();
        var vertexMap = new Dictionary<int, int>
        {
            [start] = start,
            [end] = end,
        };
        var edges = body.Edges.Select(edge => edge with { Uses = null }).ToImmutableArray().ToBuilder();
        var thirdFace = third.Faces[0];
        var trims = third.Loops[thirdFace.Loops.Single()].Trims.ToBuilder();
        for (var i = 0; i < trims.Count; i++)
        {
            var edgeId = trims[i].Edge!.Value;
            if (edgeId == hinge)
                continue;
            var edge = third.Edges[edgeId];
            trims[i] = trims[i] with { Edge = edges.Count };
            edges.Add(edge with { StartVertex = Vertex(edge.StartVertex!.Value), EndVertex = Vertex(edge.EndVertex!.Value), Uses = null });
        }

        var shell = body.Shells[0];
        return body with
        {
            Vertices = vertices.ToImmutable(),
            Edges = edges.ToImmutable(),
            Loops = body.Loops.Add(new(trims.ToImmutable())),
            Faces = body.Faces.Add(thirdFace with { Loops = [body.Loops.Length] }),
            Shells = [shell with { Faces = shell.Faces.Add(new(2, false)).Add(new(2, true)) }],
        };

        int Vertex(int source)
        {
            if (vertexMap.TryGetValue(source, out var id))
                return id;
            id = vertices.Count;
            vertices.Add(third.Vertices[source]);
            vertexMap.Add(source, id);
            return id;
        }
    }

    private static Brep TwoPanels()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        return BrepPrimitives.CreateSplineSheetGrid(plane.CreatePatch(new(0, -1, 2, 1)), [], [0d]);
    }

    private static Brep ReferenceBox(double x = 8) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-4, -4, -1)), x, 8, 1);
}
