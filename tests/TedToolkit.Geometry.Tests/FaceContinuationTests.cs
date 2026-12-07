using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceContinuationTests
{
    private const string Fixture = "face_continuation";
    private const string Reference = "TEDTOOLKIT_FACE_CONTINUATION_REFERENCE";

    [Test]
    [Arguments("bore")]
    [Arguments("plane")]
    [Arguments("shifted-plane")]
    [Arguments("cylinder")]
    [Arguments("swapped")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    public async Task Should_match_pinned_face_continuation_and_pick_expansion(string name)
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, name);
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record);
        var decisions = native[$"{name}-pairs"];
        for (var i = 0; i < decisions.Length; i += 4)
        {
            BrepEdgeId edge = new((int)decisions[i]);
            BrepFaceId first = new((int)decisions[i + 1]);
            BrepFaceId second = new((int)decisions[i + 2]);
            var expected = decisions[i + 3] == 1 ? BrepFaceContinuation.Proved : BrepFaceContinuation.Undecided;
            await Assert.That(body.GetFaceContinuation(edge, first, second)).IsEqualTo(expected).Because($"{name} edge {edge.Index}");
            await Assert.That(body.GetFaceContinuation(edge, second, first)).IsEqualTo(expected);
        }
        foreach (var mode in new[] { "grow", "keep", "picks" })
        {
            var row = native[$"{name}-{mode}"];
            var position = 0;
            var seeds = ReadIndices().Select(i => new BrepFaceId(i)).ToArray();
            var keep = ReadIndices().Select(i => new BrepEdgeId(i)).ToArray();
            var expected = string.Join(",", ReadIndices());
            var bySnapshot = body.FindFacesOnOneSurface(seeds, keep);
            await Assert.That(string.Join(",", bySnapshot.Select(f => f.Index))).IsEqualTo(expected).Because($"{name} {mode}");
            var byRecord = BrepOperations.FindFacesOnOneSurface(record, seeds, keep);
            await Assert.That(string.Join(",", byRecord.Select(f => f.Index))).IsEqualTo(expected);

            int[] ReadIndices()
            {
                var count = (int)row[position++];
                var result = new int[count];
                for (var i = 0; i < count; i++)
                    result[i] = (int)row[position++];
                return result;
            }
        }
    }

    [Test]
    public async Task Should_require_the_analytic_dimensions_to_agree_exactly()
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "cylinder");
        var record = SolidCoreBrepReference.Read(source);
        var pair = native["cylinder-pairs"];
        BrepEdgeId edge = new((int)pair[0]);
        BrepFaceId first = new((int)pair[1]);
        BrepFaceId second = new((int)pair[2]);
        var face = record.Faces[second.Index];
        var label = (CylinderSurfaceRecord)face.SurfaceLabel!;
        var altered = face with { SurfaceLabel = label with { Radius = Math.BitIncrement(label.Radius) } };
        var body = BrepConverter.ToKernel(record with { Faces = record.Faces.SetItem(second.Index, altered) });
        await Assert.That(body.GetFaceContinuation(edge, first, second)).IsEqualTo(BrepFaceContinuation.Undecided);
    }

    [Test]
    public async Task Should_validate_incidence_and_preserve_sheet_and_material_sides()
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "plane");
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record);
        var pair = native["plane-pairs"];
        BrepEdgeId edge = new((int)pair[0]);
        BrepFaceId first = new((int)pair[1]);
        BrepFaceId second = new((int)pair[2]);
        var unrelated = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).First(f => f != first && f != second);
        Action repeated = () => body.GetFaceContinuation(edge, first, first);
        await Assert.That(repeated).Throws<ArgumentException>();
        Action detached = () => body.GetFaceContinuation(edge, first, unrelated);
        await Assert.That(detached).Throws<ArgumentException>();
        Action invalidFace = () => body.FindFacesOnOneSurface([new(body.Faces.Length)]);
        await Assert.That(invalidFace).Throws<ArgumentOutOfRangeException>();
        Action invalidEdge = () => body.FindFacesOnOneSurface([first], [new(body.Edges.Length)]);
        await Assert.That(invalidEdge).Throws<ArgumentOutOfRangeException>();
        Action canceled = () => body.FindFacesOnOneSurface([first], cancellationToken: new(canceled: true));
        await Assert.That(canceled).Throws<OperationCanceledException>();
        await Assert.That(body.FindFacesOnOneSurface([]).Length).IsEqualTo(0);

        var faces = body.Faces.ToArray();
        faces[second.Index] = faces[second.Index].WithLoops(faces[second.Index].Loops.ToArray(), firstSideIsReversed: true);
        var oppositeSheet = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray());
        await Assert.That(oppositeSheet.GetFaceContinuation(edge, first, second)).IsEqualTo(BrepFaceContinuation.Undecided);

        var materialShell = new BrepShell(new(1), body.Shells[0].Faces.ToArray());
        var betweenMaterial = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            [materialShell], [new(true, []), new(false, [new(0)])]);
        await Assert.That(betweenMaterial.GetFaceContinuation(edge, first, second)).IsEqualTo(BrepFaceContinuation.Undecided);
    }
}
