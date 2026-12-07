using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ThreadRootMergeTests
{
    /// <summary>Reproduces the original threaded cut and its subsequent seam-preserving merge in C#.</summary>
    [Test]
    public async Task Should_match_the_native_cut_and_merge_when_the_thread_is_built_in_csharp()
    {
        var native = await SolidCoreReference.ReadObservations("thread_root_merge", "TEDTOOLKIT_THREAD_ROOT_MERGE_REFERENCE");
        const double pitch = 1.75;
        const double root = 5.0527847146107705;
        const double crest = 6.0875;
        const double flank = 0.5973931485540923;
        const double low = -pitch - pitch / 8;
        const double high = -pitch + pitch / 8;
        Coordinate3[] corners = [new(0, root, low), new(0, crest, low - flank), new(0, crest, high + flank), new(0, root, high)];
        var groove = new CurveRecord[corners.Length];
        for (var i = 0; i < corners.Length; i++)
            groove[i] = new SegmentRecord(corners[i], corners[(i + 1) % corners.Length]);
        var cutter = BrepOperations.SweepScrew(groove, new(0, 0, -pitch), new(0, 0, 1), pitch, 3.5, tolerance: pitch / 1e4);
        var rod = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 6, 2 * pitch));
        var cutRecord = BrepOperations.Boolean(rod, cutter, BrepBooleanOperation.Difference);
        var cut = BrepConverter.ToKernel(cutRecord, validateTopology: true);
        var expected = native["cut"];
        await CheckTopology(cut, expected);
        await Assert.That(cut.GetVolume(1e-8)).IsEqualTo(expected[4]).Within(expected[4] * 1e-8);
        await CheckFullGeometry(cut, expected);
        await Assert.That(cut.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel label && Math.Abs(label.Radius - root) < 1e-10))
            .IsEqualTo(6);
        var merged = BrepConverter.ToKernel(BrepOperations.MergeFaces(cutRecord), validateTopology: true);
        await CheckTopology(merged, native["merged"]);
        await Assert.That(merged.GetVolume(1e-8)).IsEqualTo(cut.GetVolume(1e-8)).Within(expected[4] * 1e-8);
        await CheckRootSeams(merged, (int)native["root-seams"][0], native["root-seam-endpoints"]);
        await CheckFullGeometry(merged, native["merged"]);
    }

    /// <summary>Uses the original SolidCore cut body to verify periodic root-face coverage and preserved boundaries.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_native_threaded_root_merge_after_record_import(bool keepCrossings)
    {
        var (source, native) = await SolidCoreReference.ReadRecord("thread_root_merge", "TEDTOOLKIT_THREAD_ROOT_MERGE_REFERENCE", "cut-record");
        var input = SolidCoreBrepReference.Read(source);
        var before = BrepConverter.ToKernel(input, validateTopology: true);
        await CheckTopology(before, native["cut"]);
        var keep = keepCrossings ? Enumerable.Range(0, before.Edges.Length).Where(i => i is not (36 or 46)).Select(i => new BrepEdgeId(i)).ToArray() : [];
        var record = BrepOperations.MergeFaces(input, keep);
        var merged = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = native[keepCrossings ? "kept-crossings" : "merged"];
        await CheckTopology(merged, expected);
        var volume = merged.GetVolume(1e-8);
        await Assert.That(volume).IsEqualTo(before.GetVolume(1e-8)).Within(1e-7);
        // The pinned record represents the screw flanks with fitted curves and surfaces.
        await Assert.That(volume).IsEqualTo(expected[4]).Within(1.5e-4);
        if (keepCrossings)
            return;

        await CheckRootSeams(merged, (int)native["root-seams"][0], native["root-seam-endpoints"]);
    }

    private static async Task CheckRootSeams(Brep merged, int expected, double[] endpoints)
    {
        var seams = Enumerable.Range(0, merged.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id => IsRootRuling(merged, id)).ToArray();
        await Assert.That(seams.Length).IsEqualTo(expected);
        var nativeLengths = endpoints.Chunk(6).Select(pair =>
            new Point3d(pair[0], pair[1], pair[2]).OffsetFrom(new(pair[3], pair[4], pair[5])).Length).Order().ToArray();
        var lengths = seams.Select(id =>
        {
            var edge = merged.GetEdge(id);
            return merged.GetVertex(edge.StartVertex!.Value).Point.OffsetFrom(merged.GetVertex(edge.EndVertex!.Value).Point).Length;
        }).Order().ToArray();
        for (var i = 0; i < lengths.Length; i++)
            await Assert.That(lengths[i]).IsEqualTo(nativeLengths[i]).Within(1e-9);
        foreach (var seam in seams)
        {
            var radial = merged.GetRadialEdgeUses(seam).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial[0].Face).IsNotEqualTo(radial[1].Face);
            foreach (var use in radial)
            {
                await Assert.That(merged.TryGetMaximumEdgeFaceGap(use, out var gap)).IsTrue();
                await Assert.That(gap.Target.Distance).IsLessThanOrEqualTo(merged.Tolerance);
                await Assert.That(merged.CheckFaceSeams(use.Face)).IsEqualTo(default(BrepFaceSeamCheck));
            }
        }
    }

    private static async Task CheckTopology(Brep body, double[] expected)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[2]);
    }

    private static async Task CheckFullGeometry(Brep body, double[] expected)
    {
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.GeometryChecked).IsTrue();
        await Assert.That(validation.Findings.ToArray()).IsEmpty();
        await Assert.That(validation.IsValid).IsEqualTo(expected[3] != 0);
    }

    private static bool IsRootRuling(Brep body, BrepEdgeId id)
    {
        const double radius = 5.0527847146107705;
        if (body.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end })
            return false;
        var a = body.GetVertex(start).Point;
        var b = body.GetVertex(end).Point;
        var zone = body.Tolerance;
        return Math.Abs(a.Z - b.Z) > zone && double.Hypot(a.X - b.X, a.Y - b.Y) <= zone &&
            Math.Abs(double.Hypot(a.X, a.Y) - radius) <= zone && Math.Abs(double.Hypot(b.X, b.Y) - radius) <= zone;
    }
}
