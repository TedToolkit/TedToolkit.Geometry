using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RadialTopologyTests
{
    [Test]
    public async Task Should_derive_and_preserve_the_radial_cycle_of_a_shared_edge()
    {
        var rust = await ReadRust();
        var body = BrepConverter.ToKernel(ThreeSheets());
        var radial = body.GetRadialEdgeUses(new(0)).ToArray();
        await Assert.That(radial.Select(use => (double)use.Face.Index).SequenceEqual(rust["radial"])).IsTrue();
        await Assert.That(radial.All(use => use.LoopIndex == 0 && use.TrimIndex == 0 && !use.IsUpper)).IsTrue();
        await Assert.That(rust["sheet-export-refused"].Single()).IsEqualTo(1d);
        var portable = BrepConverter.ToRecordWithRadialUses(body);
        var json = JsonSerializer.Serialize(portable);
        var imported = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(imported.Copy()))).IsEqualTo(json);
        var marked = imported.WithEdgeMassAttribute(new(0), new(1, .5)).Translate(new(2, 3, 4));
        await Assert.That(marked.GetRadialEdgeUses(new(0)).SequenceEqual(radial)).IsTrue();
        var reflected = imported.Scale(new(-1, 1, 1));
        await Assert.That(reflected.GetRadialEdgeUses(new(0)).SequenceEqual(new[] { radial[0], radial[2], radial[1] })).IsTrue();
        BrepConverter.ToRecord(reflected).ValidateStructure();

        var edge = portable.Edges[0];
        var authored = edge.Uses!.Value;
        var different = portable with { Edges = portable.Edges.SetItem(0, edge with { Uses = [authored[0], authored[2], authored[1]] }) };
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(BrepConverter.ToKernel(different))))
            .IsEqualTo(JsonSerializer.Serialize(different));

        var mesh = BrepTessellator.TessellateAll(portable);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(6);
        var shared = mesh.EdgeVertices[0];
        await Assert.That(shared.Length).IsEqualTo(2);
        await Assert.That(mesh.Triangles.Count(triangle => shared.All(index =>
            triangle.A == index || triangle.B == index || triangle.C == index))).IsEqualTo(3);
        await GeometryAssert.Close(BrepOperations.Measure(portable).SurfaceArea, 3, "three sheet areas");
    }

    [Test]
    public async Task Should_reject_invalid_radial_incidence()
    {
        var rust = await ReadRust();
        var record = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(ThreeSheets()));
        var edge = record.Edges[0];
        var uses = edge.Uses!.Value;
        ImmutableArray<EdgeUseReferenceRecord>[] invalid =
        [
            uses.RemoveAt(2),
            uses.SetItem(2, uses[1]),
            [uses[1], uses[0], uses[2]],
            uses.SetItem(1, uses[1] with { IsUpper = true }),
        ];
        for (var i = 0; i < invalid.Length; i++)
        {
            await Assert.That(rust["invalid"][i]).IsEqualTo(1d);
            var bad = record with { Edges = record.Edges.SetItem(0, edge with { Uses = invalid[i] }) };
            Func<Brep> import = () => BrepConverter.ToKernel(bad);
            await Assert.That(import).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_canonicalize_a_backwards_face_and_reanchor_a_reflected_seam()
    {
        var rust = await ReadRust();
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var backward = sheet with { Shells = [sheet.Shells[0] with { Faces = [new(0, true)] }] };
        var portable = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(backward));
        var canonical = portable.CanonicalizeTopology();
        canonical.ValidateStructure();
        var originalPositions = portable.Edges.Select(edge => (double)edge.Uses!.Value.Single().TrimIndex);
        var canonicalPositions = canonical.Edges.Select(edge => (double)edge.Uses!.Value.Single().TrimIndex);
        await Assert.That(originalPositions.SequenceEqual(new[] { 0d, 1d, 2d, 3d })).IsTrue();
        await Assert.That(rust["backwards"].Take(2).SequenceEqual(new[] { 1d, 1d })).IsTrue();
        await Assert.That(canonicalPositions.SequenceEqual(rust["backwards"].Skip(2))).IsTrue();
        await Assert.That(canonical.Vertices[0].Point).IsEqualTo(new Coordinate3(0, 1, 0));
        await Assert.That(canonical.Loops[0].Trims[3].Edge).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(canonical.CanonicalizeTopology())).IsEqualTo(JsonSerializer.Serialize(canonical));
        await GeometryAssert.Close(BrepOperations.Measure(canonical).SurfaceArea, 1, "canonical sheet area");

        var tube = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3.5, 0, 360);
        var attributed = BrepConverter.ToRecordWithRadialUses(tube);
        var seam = attributed.Edges.Select((edge, i) => (edge, i)).First(item =>
            item.edge.Uses is { Length: 2 } uses && uses[0].Face == uses[1].Face).i;
        var source = BrepConverter.ToKernel(attributed);
        var reflected = source.Scale(new(-1, 1, 1));
        await Assert.That(reflected.GetRadialEdgeUses(new(seam))[0]).IsEqualTo(source.GetRadialEdgeUses(new(seam))[1]);
        BrepConverter.ToRecord(reflected).ValidateStructure();

        var legacy = BrepConverter.ToRecord(tube);
        var materialFirst = legacy with { Regions = [.. legacy.Regions.Reverse()] };
        var reordered = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(materialFirst));
        await Assert.That(reordered.Edges[seam].Uses!.Value[0].TrimIndex).IsEqualTo(attributed.Edges[seam].Uses!.Value[1].TrimIndex);
        var exteriorFirst = reordered.CanonicalizeTopology();
        exteriorFirst.ValidateStructure();
        await Assert.That(exteriorFirst.Regions[0].IsExterior).IsTrue();
        var canonicalSeams = exteriorFirst.Edges.Where(edge =>
            edge.Uses is { Length: 2 } uses && uses[0].Face == uses[1].Face).ToArray();
        await Assert.That(canonicalSeams.Length).IsEqualTo(2);
        var exteriorUse = exteriorFirst.Regions[0].Shells[0];
        foreach (var item in canonicalSeams)
        {
            var uses = item.Uses!.Value;
            var face = exteriorFirst.Shells[exteriorUse.Shell].Faces.Single(side => side.Face == uses[0].Face);
            await Assert.That(uses[0].TrimIndex == (face.IsReversed ^ exteriorUse.IsReversed
                ? Math.Max(uses[0].TrimIndex, uses[1].TrimIndex)
                : Math.Min(uses[0].TrimIndex, uses[1].TrimIndex))).IsTrue();
        }
    }

    [Test]
    public async Task Should_match_native_closed_and_nonmanifold_edge_incidences()
    {
        var rust = await ReadRust();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        await Assert.That(BrepConverter.ToRecord(box).Edges.All(edge => edge.Uses is null)).IsTrue();
        var full = BrepConverter.ToRecordWithRadialUses(box).CanonicalizeTopology();
        full.ValidateStructure();
        var paired = full.Edges.Count(edge => edge.Uses is { Length: 2 } uses && uses[0].IsUpper != uses[1].IsUpper);
        double[] closed = [full.Edges.Length, paired];
        await Assert.That(closed.SequenceEqual(rust["box"])).IsTrue();
        var measures = BrepOperations.Measure(full);
        await GeometryAssert.Close(measures.Volume, 1000, "canonical box volume");
        await GeometryAssert.Close(measures.SurfaceArea, 600, "canonical box area");

        var selected = FindTopEdge(box);
        var swept = BrepPrimitives.CreateNonManifoldLinearSweep(box, new(box, edges: [selected]), new(0, 0, 1), 5);
        var id = FindTopEdge(swept);
        var cycle = swept.GetRadialEdgeUses(id).ToArray();
        var directions = cycle.Select(use => Direction(swept.GetFace(use.Face))).ToArray();
        var primary = Array.IndexOf(directions, 0);
        await Assert.That(primary).IsGreaterThanOrEqualTo(0);
        var edge = swept.GetEdge(id);

        static int Direction(BrepFace face)
        {
            var (u, v) = (face.Surface.DomainU, face.Surface.DomainV);
            var point = face.Surface.Evaluate(double.Lerp(u.Start, u.End, .5), double.Lerp(v.Start, v.End, .5));
            return point.Y > 1e-6 ? 0 : point.Z < 10 ? 1 : 2;
        }
    }

    private static BrepEdgeId FindTopEdge(Brep body)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            if (a.Y == 0 && b.Y == 0 && a.Z == 10 && b.Z == 10 && Math.Abs(a.X - b.X) == 10)
                return new(i);
        }
        throw new InvalidOperationException("Cannot locate the shared top edge.");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("radial_topology", "TEDTOOLKIT_RADIAL_TOPOLOGY_SOLIDCORE_REFERENCE");

    private static BrepRecord ThreeSheets() => JoinedSheets([new(1, 0), new(0, -1), new(0, 1)]);

    internal static BrepRecord JoinedSheets(ReadOnlySpan<Coordinate2> rays)
    {
        var vertices = new List<VertexRecord> { new(default, null), new(new(0, 0, 1), null) };
        var edges = new List<EdgeRecord> { Line(0, 1) };
        var faces = new List<FaceRecord>();
        var loops = new List<LoopRecord>();
        Coordinate2[] uv = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        foreach (var ray in rays)
        {
            var n = vertices.Count;
            vertices.Add(new(new(ray.X, ray.Y, 1), null));
            vertices.Add(new(new(ray.X, ray.Y, 0), null));
            int[] boundary = [0, edges.Count, edges.Count + 1, edges.Count + 2];
            edges.AddRange([Line(1, n), Line(n, n + 1), Line(n + 1, 0)]);
            faces.Add(FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(0, 0, 1), new(ray.X, ray.Y, 0)),
                new(0, 0, 1, 1), [loops.Count]));
            loops.Add(new([.. boundary.Select((edge, i) => new TrimRecord(edge, null, false,
                new SplineCurve2dRecord(1, [uv[i], uv[(i + 1) % 4]], [0, 0, 1, 1])))]));
        }
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [.. faces],
            [new([.. Enumerable.Range(0, faces.Count).Select(face => new FaceUseRecord(face, false))], [])],
            [new(true, false, [new(0, false)])]);

        EdgeRecord Line(int a, int b) => new(new SegmentRecord(vertices[a].Point, vertices[b].Point), 0, 1, a, b, false, null);
    }
}
