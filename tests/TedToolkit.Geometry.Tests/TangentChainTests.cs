using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TangentChainTests
{
    private const string Fixture = "tangent_chains";
    private const string ReferenceVariable = "TEDTOOLKIT_TANGENT_CHAINS_REFERENCE";
    private const double Smooth = .5 * Math.PI / 180;

    [Test]
    [Arguments("edges-stadium", "stadium")]
    [Arguments("edges-stadium-skip", "stadium")]
    [Arguments("edges-stadium-picks", "stadium")]
    [Arguments("edges-box", "box")]
    [Arguments("edges-sheet", "sheet")]
    [Arguments("edges-boss-140", "boss-140")]
    [Arguments("edges-boss-145", "boss-145")]
    [Arguments("edges-boss-250", "boss-250")]
    [Arguments("edges-overhang", "overhang")]
    public async Task Should_follow_crease_edges_in_native_record_order(string key, string geometry)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, ReferenceVariable, geometry);
        var record = SolidCoreBrepReference.Read(source);
        var row = ReadRow(observations[key]);
        var chain = BrepOperations.FindTangentEdgeChain(record, ToEdges(row.Picks), row.Angle, ToEdges(row.Skipped));

        await AssertOrder(chain.Members.Select(id => id.Index), row.Members);
        await AssertOrder(chain.UndecidedEdges.Select(id => id.Index), row.Undecided);
    }

    [Test]
    [Arguments("faces-stadium", "stadium")]
    [Arguments("faces-stadium-picks", "stadium")]
    [Arguments("faces-box", "box")]
    [Arguments("faces-kink-above", "kink")]
    [Arguments("faces-kink-below", "kink")]
    [Arguments("faces-kink-level", "kink")]
    public async Task Should_walk_faces_only_across_certified_smooth_edges(string key, string geometry)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, ReferenceVariable, geometry);
        var record = SolidCoreBrepReference.Read(source);
        var row = ReadRow(observations[key]);
        var chain = BrepOperations.FindTangentFaceChain(record, row.Picks.Select(index => new BrepFaceId(index)).ToArray(), row.Angle);

        await AssertOrder(chain.Members.Select(id => id.Index), row.Members);
        await AssertOrder(chain.UndecidedEdges.Select(id => id.Index), row.Undecided);
    }

    [Test]
    public async Task Should_validate_chain_arguments_and_observe_cancellation()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        Action noEdges = () => box.FindTangentEdgeChain([], Smooth);
        await Assert.That(noEdges).Throws<ArgumentException>();
        Action noFaces = () => box.FindTangentFaceChain([], Smooth);
        await Assert.That(noFaces).Throws<ArgumentException>();
        Action badFace = () => box.FindTangentFaceChain([new(box.Faces.Length)], Smooth);
        await Assert.That(badFace).Throws<ArgumentOutOfRangeException>();
        Action badEdge = () => box.FindTangentEdgeChain([new(-1)], Smooth);
        await Assert.That(badEdge).Throws<ArgumentOutOfRangeException>();
        Action badSkip = () => box.FindTangentEdgeChain([new(0)], Smooth, [new(box.Edges.Length)]);
        await Assert.That(badSkip).Throws<ArgumentOutOfRangeException>();
        Action badAngle = () => box.FindTangentFaceChain([new(0)], Math.PI / 2);
        await Assert.That(badAngle).Throws<ArgumentOutOfRangeException>();
        var token = new CancellationToken(canceled: true);
        Action canceledEdges = () => box.FindTangentEdgeChain([new(0)], Smooth, cancellationToken: token);
        await Assert.That(canceledEdges).Throws<OperationCanceledException>();
        Action canceledFaces = () => box.FindTangentFaceChain([new(0)], Smooth, token);
        await Assert.That(canceledFaces).Throws<OperationCanceledException>();
    }

    private static async Task AssertOrder(IEnumerable<int> actual, int[] expected)
    {
        await Assert.That(string.Join(",", actual)).IsEqualTo(string.Join(",", expected));
    }

    private static BrepEdgeId[] ToEdges(int[] indices) => Array.ConvertAll(indices, index => new BrepEdgeId(index));

    private static (double Angle, int[] Picks, int[] Skipped, int[] Members, int[] Undecided) ReadRow(double[] row)
    {
        var next = 1;
        return (row[0], ReadIndices(), ReadIndices(), ReadIndices(), ReadIndices());

        int[] ReadIndices()
        {
            var length = (int)row[next++];
            var indices = new int[length];
            for (var i = 0; i < indices.Length; i++)
                indices[i] = (int)row[next++];
            return indices;
        }
    }
}
