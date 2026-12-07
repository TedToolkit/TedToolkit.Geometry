using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class ChamferCrossingEndsTests
{
    private const double Tolerance = 1e-8;

    /// <summary>Closes all four crossing ends on the native octagonal stock and retains the face order of the picks.</summary>
    [Test]
    [Arguments(1.2, false)]
    [Arguments(1.5, false)]
    [Arguments(2d, false)]
    [Arguments(2d, true)]
    public async Task Should_build_the_native_top_chamfers_across_the_short_edges(double setback, bool placed)
    {
        // solidcore-ops/tests/blend_chamfer_corner.rs::top_chamfers_past_the_end_collision_meet_on_the_vertical_chamfers.
        var frame = placed ? Frame3d.Identity.Rotate(new(1, 2, 3), .37).Translate(new(23, -19, 7)) : Frame3d.Identity;
        var stock = CreateOctagonalStock(frame).WithFaceMassAttribute(new(0), new(7, .125));
        Point3d[] edgeMidpoints = [new(10, 0, 20), new(10, 20, 20), new(0, 10, 20), new(20, 10, 20)];
        Point3d[] bevelSites = [new(10, setback / 2, 20 - setback / 2), new(10, 20 - setback / 2, 20 - setback / 2),
            new(setback / 2, 10, 20 - setback / 2), new(20 - setback / 2, 10, 20 - setback / 2)];
        var picks = edgeMidpoints.Select(point => FindMidpointEdge(stock, frame.ToWorld(point))).ToArray();
        if (placed)
        {
            Array.Reverse(picks);
            Array.Reverse(bevelSites);
        }
        var overlap = setback - 1;
        var expected = 7840 - 32 * setback * setback - 4 * setback * setback * setback / 3 + 8 * overlap * overlap * overlap / 3;

        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfers(stock, picks, setback, out var result, out var bevels, Tolerance)).IsTrue();
        var body = RoundTrip(result!);

        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(14);
        await Assert.That(body.Edges.Length).IsEqualTo(36);
        await Assert.That(body.Vertices.Length).IsEqualTo(24);
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(expected).Within(Tolerance);
        await Assert.That(body.GetFace(new(0)).MassAttribute).IsEqualTo(stock.GetFace(new(0)).MassAttribute);
        await Assert.That(stock.GetVolume(1e-10)).IsEqualTo(7840d).Within(Tolerance);
        await Assert.That(bevels.Count).IsEqualTo(4);
        for (var i = 0; i < bevels.Count; i++)
        {
            var point = frame.ToWorld(bevelSites[i]);
            var support = body.GetFace(bevels[i]).Plane!;
            var uv = support.GetParameters(point);
            await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(body.GetFace(bevels[i]).MassAttribute).IsNull();
        }

        var links = new List<BrepEdgeId>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            BrepEdgeId id = new(i);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            if (uses.All(use => bevels.Contains(use.Face)))
                links.Add(id);
        }
        await Assert.That(links.Count).IsEqualTo(4);
        foreach (var x in new[] { 1, -1 })
        foreach (var y in new[] { 1, -1 })
        {
            var cornerX = x > 0 ? 0 : 20;
            var cornerY = y > 0 ? 0 : 20;
            var a = frame.ToWorld(new Point3d(cornerX + x * setback, cornerY + y * setback, 20));
            var b = frame.ToWorld(new Point3d(cornerX + x, cornerY + y, 21 - setback));
            var edge = links.Single(id => HasEndpoints(body, id, a, b));
            await AssertSharedTrimLift(body, edge);
        }
    }

    /// <summary>Finds the short connector of a trapezoid even when the input pick order is reversed.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_chamfer_the_diverging_sloped_edges_in_either_order(bool reversed)
    {
        // solidcore-ops/tests/blend_chamfer_corner.rs::sloping_top_chamfers_do_not_depend_on_the_edges_orientation.
        Point2d[] corners = [new(-1, 0), new(1, 0), new(3, 10), new(-3, 10)];
        if (reversed)
            Array.Reverse(corners);
        var stock = CreatePrism(corners, Frame3d.Identity, 10);
        BrepEdgeId[] picks = [FindMidpointEdge(stock, new(2, 5, 10)), FindMidpointEdge(stock, new(-2, 5, 10))];
        if (reversed)
            Array.Reverse(picks);
        const double setback = 1.2;
        var scale = Math.Sqrt(1.04);
        var overlap = scale * setback - 1;
        // At depth d, the retained width is max(0, 2(1 + y/5 - scale * (setback-d))).
        var expected = 400 - 10 * scale * setback * setback + 5 * overlap * overlap * overlap / (3 * scale);

        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfers(stock, picks, setback, out var result, out var bevels, Tolerance)).IsTrue();
        var body = result!;
        await Assert.That(body.Faces.Length).IsEqualTo(8);
        await Assert.That(body.Edges.Length).IsEqualTo(18);
        await Assert.That(body.Vertices.Length).IsEqualTo(12);
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(expected).Within(Tolerance);
        var joint = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            body.GetRadialEdgeUses(id).ToArray().All(use => bevels.Contains(use.Face)));
        await Assert.That(HasEndpoints(body, joint, new(0, 5 * overlap, 10), new(0, 0, 10 - setback + 1 / scale))).IsTrue();
        await AssertSharedTrimLift(body, joint);
    }

    /// <summary>Closes one touching corner at a vertex while the other three corners form crossing edges.</summary>
    [Test]
    public async Task Should_cross_three_connectors_and_collapse_the_touching_short_edge()
    {
        const double setback = 1.25;
        var stock = CreatePrism([new(2.5, 0), new(18, 0), new(20, 2), new(20, 18),
            new(18, 20), new(2, 20), new(0, 18), new(0, 2.5)], Frame3d.Identity, 20);
        BrepEdgeId[] picks = [FindMidpointEdge(stock, new(10.25, 0, 20)), FindMidpointEdge(stock, new(10, 20, 20)),
            FindMidpointEdge(stock, new(0, 10.25, 20)), FindMidpointEdge(stock, new(20, 10, 20))];

        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfers(stock, picks, setback, out var result, out var bevels, Tolerance)).IsTrue();
        var body = RoundTrip(result!);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((14, 35, 23));
        // For each top slice inset by a, subtract triangles of legs max(0, 2.5 - 2a) and
        // max(0, 2 - 2a) at the other three corners from the square of side 20 - 2a.
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(186377d / 24).Within(Tolerance);

        var at = new Point3d(1.25, 1.25, 20);
        var touching = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length).Single(i =>
            body.GetVertex(new(i)).Point.OffsetFrom(at).Length <= Tolerance));
        var incident = new HashSet<BrepFaceId>();
        var bridges = new List<BrepEdgeId>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            BrepEdgeId id = new(i);
            var edge = body.GetEdge(id);
            var radial = body.GetRadialEdgeUses(id).ToArray();
            if (edge.StartVertex == touching || edge.EndVertex == touching)
                incident.UnionWith(radial.Select(use => use.Face));
            if (radial.Length == 2 && radial.All(use => bevels.Contains(use.Face)))
                bridges.Add(id);
        }
        await Assert.That(incident.Count).IsEqualTo(4);
        await Assert.That(incident.Contains(bevels[0]) && incident.Contains(bevels[2])).IsTrue();
        await Assert.That(bridges.Count).IsEqualTo(3);
        foreach (var (a, b) in new (Point3d, Point3d)[]
                 {
                     (new(18.75, 1.25, 20), new(19, 1, 19.75)),
                     (new(18.75, 18.75, 20), new(19, 19, 19.75)),
                     (new(1.25, 18.75, 20), new(1, 19, 19.75)),
                 })
        {
            var bridge = bridges.Single(id => HasEndpoints(body, id, a, b));
            await AssertSharedTrimLift(body, bridge);
        }
    }

    /// <summary>Leaves the exact short-edge collapse and preceding non-overlap to the ordinary chamfer path.</summary>
    [Test]
    [Arguments(.5)]
    [Arguments(1d)]
    [Arguments(1.000001)]
    public async Task Should_not_enter_the_crossing_fallback_before_strict_overlap(double setback)
    {
        var body = CreateOctagonalStock(Frame3d.Identity);
        BrepEdgeId[] picks = [FindMidpointEdge(body, new(10, 0, 20)), FindMidpointEdge(body, new(10, 20, 20)),
            FindMidpointEdge(body, new(0, 10, 20)), FindMidpointEdge(body, new(20, 10, 20))];

        await Assert.That(body.TryInsertCrossingEndChamfers(picks, setback, out var declined, out var faces, Tolerance, default)).IsFalse();
        await Assert.That(declined).IsNull();
        await Assert.That(faces).IsEmpty();
    }

    /// <summary>Refuses a genuine scalar overlap that runs along both parallel edges of a thin wall.</summary>
    [Test]
    public async Task Should_refuse_nonlocal_parallel_chamfer_overlap()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 10, 10);
        BrepEdgeId[] picks = [FindMidpointEdge(body, new(0, 5, 10)), FindMidpointEdge(body, new(2, 5, 10))];

        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfers(body, picks, 1.2, out var declined, out var faces, Tolerance)).IsFalse();
        await Assert.That(declined).IsNull();
        await Assert.That(faces).IsEmpty();
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(200d).Within(Tolerance);
    }

    private static Brep CreateOctagonalStock(Frame3d frame) => CreatePrism(
        [new(2, 0), new(18, 0), new(20, 2), new(20, 18), new(18, 20), new(2, 20), new(0, 18), new(0, 2)], frame, 20);

    private static Brep CreatePrism(Point2d[] corners, Frame3d frame, double height)
    {
        var segments = corners.Select((point, i) => new ProfileLine(point, corners[(i + 1) % corners.Length]));
        return BrepPrimitives.CreateProfilePrism(new(new([.. segments]), []), frame, 0, height);
    }

    private static BrepEdgeId FindMidpointEdge(Brep body, Point3d target) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
    {
        var edge = body.GetEdge(new(i));
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(target).Length <= Tolerance;
    }));

    private static bool HasEndpoints(Brep body, BrepEdgeId id, Point3d a, Point3d b)
    {
        var edge = body.GetEdge(id);
        var start = body.GetVertex(edge.StartVertex!.Value).Point;
        var end = body.GetVertex(edge.EndVertex!.Value).Point;
        return start.OffsetFrom(a).Length <= Tolerance && end.OffsetFrom(b).Length <= Tolerance ||
               start.OffsetFrom(b).Length <= Tolerance && end.OffsetFrom(a).Length <= Tolerance;
    }

    private static Brep RoundTrip(Brep body)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var copy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        BrepConverter.ValidateRecord(copy);
        return BrepConverter.ToKernel(copy, validateTopology: true);
    }

    private static async Task AssertSharedTrimLift(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        var uses = body.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        foreach (var occurrence in uses)
        foreach (var t in new[] { .23, .68 })
        {
            var fraction = occurrence.IsUpper ? 1 - t : t;
            await Assert.That(body.TryEvaluateEdgeUseUv(occurrence, new(occurrence.Face, false), fraction,
                out var uv, recoverMissingTrim: false)).IsTrue();
            await Assert.That(uv.IsProjected).IsFalse();
            var lifted = body.GetFace(occurrence.Face).Surface.Evaluate(uv.Point.X, uv.Point.Y);
            await Assert.That(lifted.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(t))).Length).IsLessThanOrEqualTo(Tolerance);
        }
    }
}
