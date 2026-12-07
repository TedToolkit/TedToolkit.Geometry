using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class BlendWedgeAgreementTests
{
    private const string SizedChamferFixture = "native_sized_chamfer";
    private const string SizedChamferReference = "TEDTOOLKIT_SIZED_CHAMFER_REFERENCE";
    private const string TangentChainsFixture = "tangent_chains";
    private const string TangentChainsReference = "TEDTOOLKIT_TANGENT_CHAINS_REFERENCE";

    /// <summary>Verifies that square wedges agree and an empty or single-edge selection is valid.</summary>
    [Test]
    public async Task Should_accept_equal_wedges_and_small_selections()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(SizedChamferFixture, SizedChamferReference, "box-source");
        var record = SolidCoreBrepReference.Read(source);
        var selectedEdge = new BrepEdgeId((int)observations["box-ridge"].Single());
        var otherEdge = new BrepEdgeId(selectedEdge.Index == 0 ? 1 : 0);
        var before = JsonSerializer.Serialize(record);

        await Assert.That(BrepOperations.EdgesShareWedge(record, [selectedEdge, otherEdge])).IsTrue();
        await Assert.That(BrepOperations.EdgesShareWedge(record, [selectedEdge])).IsTrue();
        await Assert.That(BrepOperations.EdgesShareWedge(record, [])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    /// <summary>Verifies that the unequal captured midpoint angles of the tilted rim do not agree in either order.</summary>
    [Test]
    public async Task Should_reject_edges_with_different_native_midpoint_angles()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(SizedChamferFixture, SizedChamferReference, "tilted-source");
        var record = SolidCoreBrepReference.Read(source);
        var edges = Array.ConvertAll(observations["tilted-ridge"], index => new BrepEdgeId((int)index));
        var nativeSupports = observations["tilted-supports"];
        var difference = Math.Abs(nativeSupports[8] - nativeSupports[19]);

        await Assert.That(difference).IsGreaterThan(1e-6);
        await Assert.That(BrepOperations.EdgesShareWedge(record, edges)).IsFalse();
        await Assert.That(BrepOperations.EdgesShareWedge(record, [edges[1], edges[0]])).IsFalse();
    }

    /// <summary>Verifies that a later invalid edge remains an argument error even when the earlier wedges differ.</summary>
    [Test]
    public async Task Should_validate_all_edges_before_comparing_wedges()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(SizedChamferFixture, SizedChamferReference, "tilted-source");
        var record = SolidCoreBrepReference.Read(source);
        var edges = Array.ConvertAll(observations["tilted-ridge"], index => new BrepEdgeId((int)index));

        await Assert.That(() => BrepOperations.EdgesShareWedge(record, [.. edges, new BrepEdgeId(record.Edges.Length)]))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Verifies that an edge bounding only one sheet face has no blend wedge.</summary>
    [Test]
    public async Task Should_refuse_a_single_sided_sheet_edge()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(TangentChainsFixture, TangentChainsReference, "sheet");
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var edge = new BrepEdgeId((int)observations["edges-sheet"][2]);

        await Assert.That(body.GetRadialEdgeUses(edge).Length).IsEqualTo(1);
        await Assert.That(BrepOperations.EdgesShareWedge(record, [edge])).IsFalse();
    }

    /// <summary>Verifies that two regular midpoint normals are insufficient at a smooth continuation.</summary>
    [Test]
    public async Task Should_refuse_a_smooth_edge_even_when_its_midpoint_normals_can_be_read()
    {
        var (source, _) = await SolidCoreReference.ReadRecord(TangentChainsFixture, TangentChainsReference, "stadium");
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var smoothEdge = new BrepEdgeId(2);

        await Assert.That(body.TryGetChamferSupports(smoothEdge, out var supports)).IsTrue();
        await Assert.That(supports.OutwardNormalAngleRadians).IsLessThan(1e-6);
        await Assert.That(BrepOperations.EdgesShareWedge(record, [smoothEdge])).IsFalse();
    }

    /// <summary>Verifies that distinct faces must traverse their common edge in opposite directions.</summary>
    [Test]
    public async Task Should_refuse_a_box_edge_when_its_face_traversals_agree()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(SizedChamferFixture, SizedChamferReference, "box-source");
        var record = SolidCoreBrepReference.Read(source);
        var edge = new BrepEdgeId((int)observations["box-ridge"].Single());
        var face = (int)observations["box-supports"][4];
        var shellIndex = record.Regions.Single(region => !region.IsExterior && !region.IsVoid).Shells.Single().Shell;
        var shell = record.Shells[shellIndex];
        var useIndex = Enumerable.Range(0, shell.Faces.Length).Single(index => shell.Faces[index].Face == face);
        var use = shell.Faces[useIndex];
        var inconsistent = record with
        {
            Shells = record.Shells.SetItem(shellIndex, shell with
            {
                Faces = shell.Faces.SetItem(useIndex, use with { IsReversed = !use.IsReversed }),
            }),
        };

        var uses = BrepConverter.ToKernel(inconsistent).GetRadialEdgeUses(edge).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses[0].Face).IsNotEqualTo(uses[1].Face);
        await Assert.That(BrepOperations.EdgesShareWedge(record, [edge])).IsTrue();
        await Assert.That(BrepOperations.EdgesShareWedge(inconsistent, [edge])).IsFalse();
    }

    /// <summary>Verifies that a knife cusp remains eligible even though its tangent planes coincide.</summary>
    [Test]
    public async Task Should_admit_a_knife_cusp()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(
            "knife_chamfer", "TEDTOOLKIT_KNIFE_CHAMFER_REFERENCE", "tip-source");
        var record = SolidCoreBrepReference.Read(source);
        var edge = new BrepEdgeId((int)observations["tip-ridge"].Single());

        await Assert.That(BrepOperations.EdgesShareWedge(record, [edge])).IsTrue();
    }
}
