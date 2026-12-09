// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the pinned operands from solidcore/tests/issue_18166_g2_round_cut_by_carried_body.rs.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class Issue18166PairedBoundaryImprintTests
{
    private const double RoundedCrossing = 0.031537612228894334;
    private const double CarriedCrossing = 0.9015726499966994;
    private const double CarriedOldStation = 0.9009218543625318;
    private const double StationSlack = 2e-8;
    private const double PositionSlack = 2e-7;

    /// <summary>Imprints the new crossing on both held edges and preserves the earlier shared endpoint.</summary>
    [Test]
    public async Task Should_imprint_a_new_paired_boundary_crossing_on_the_native_rounded_and_carried_bodies()
    {
        var rounded = await LoadArchived("rounded");
        var carried = await LoadArchived("carried");
        var roundedOrigin = new OperandSnapshot(rounded);
        var carriedOrigin = new OperandSnapshot(carried);
        var roundedFace = new BrepFaceId(8);
        var roundedEdge = new BrepEdgeId(3);
        var carriedEdge = new BrepEdgeId(11);
        var oldRoundedVertex = new BrepVertexId(3);
        var roundedPoint = rounded.GetEdge(roundedEdge).Curve.Evaluate(RoundedCrossing);
        var carriedPoint = carried.GetEdge(carriedEdge).Curve.Evaluate(CarriedCrossing);
        var oldRoundedPoint = rounded.GetVertex(oldRoundedVertex).Point;
        var oldCarriedPoint = carried.GetEdge(carriedEdge).Curve.Evaluate(CarriedOldStation);

        var (first, second) = Brep.MatchBooleanOperandTolerances(rounded, carried);
        var discovery = ProtoTopologyManager.IntersectBodyFaces(first, second, Math.Max(first.Tolerance, second.Tolerance),
            applyBooleanStripRules: true);
        var graph = discovery.Topology;
        var (roundedImprint, carriedImprint) = graph.ImprintFaceSections(discovery.First, discovery.Second,
            discovery.Edges.AsSpan(), trackProvenance: true);

        var sectionId = discovery.Edges.First(id => IsRetainedSection(graph.GetEdge(id)));
        var section = graph.GetEdge(sectionId);
        var crossing = section.Start!.Value;
        var definition = section.StartDefinition!.Value;
        var contact = graph.GetDefinitions(crossing)[definition];
        await Assert.That(contact.First?.Witness.Face == roundedFace && contact.First?.Witness.Edge == roundedEdge).IsTrue();
        await Assert.That(contact.Second?.Witness.Face is null && contact.Second?.Witness.Edge == carriedEdge).IsTrue();

        var roundedVertex = roundedImprint.Vertices[new(crossing, definition, false)];
        var carriedVertex = carriedImprint.Vertices[new(crossing, definition, true)];
        var actualRoundedPoint = roundedImprint.Body.GetVertex(roundedVertex).Point;
        var actualCarriedPoint = carriedImprint.Body.GetVertex(carriedVertex).Point;
        await Assert.That(actualRoundedPoint.OffsetFrom(roundedPoint).Length).IsLessThan(PositionSlack);
        await Assert.That(actualCarriedPoint.OffsetFrom(carriedPoint).Length).IsLessThan(PositionSlack);
        await Assert.That(actualRoundedPoint.OffsetFrom(actualCarriedPoint).Length).IsLessThan(PositionSlack);
        await AssertHeldEdgeSplit(roundedImprint, roundedEdge, roundedVertex, RoundedCrossing);
        await AssertHeldEdgeSplit(carriedImprint, carriedEdge, carriedVertex, CarriedCrossing);

        var roundedSection = roundedImprint.Edges[(sectionId, false)];
        var carriedSection = carriedImprint.Edges[(sectionId, true)];
        await Assert.That(IsEndpoint(roundedImprint.Body.GetEdge(roundedSection), roundedVertex)).IsTrue();
        await Assert.That(IsEndpoint(carriedImprint.Body.GetEdge(carriedSection), carriedVertex)).IsTrue();
        await Assert.That(carriedImprint.Edits!.GetEdgeSource(carriedSection.Index)).IsEqualTo(carriedEdge.Index);
        var descendants = roundedImprint.FaceDescendants[roundedFace];
        await Assert.That(roundedImprint.Body.GetRadialEdgeUses(roundedSection).ToArray()
            .Any(use => descendants.Contains(use.Face))).IsTrue();

        await Assert.That(roundedImprint.Body.GetVertex(oldRoundedVertex).Point).IsEqualTo(oldRoundedPoint);
        await Assert.That(roundedVertex).IsNotEqualTo(oldRoundedVertex);
        var oldContact = roundedImprint.Vertices.First(entry =>
            !entry.Key.IsSecond && entry.Value == oldRoundedVertex && entry.Key.Vertex != crossing &&
            carriedImprint.Vertices.TryGetValue(entry.Key with { IsSecond = true }, out var peer) &&
            carriedImprint.Body.GetVertex(peer).Point.OffsetFrom(oldCarriedPoint).Length < PositionSlack &&
            graph.GetIncidentEdges(entry.Key.Vertex).ToArray().Any(id => id != sectionId && discovery.Edges.Contains(id)));
        var oldCarriedVertex = carriedImprint.Vertices[oldContact.Key with { IsSecond = true }];
        await Assert.That(oldCarriedVertex).IsNotEqualTo(carriedVertex);
        await AssertHeldEdgeSplit(carriedImprint, carriedEdge, oldCarriedVertex, CarriedOldStation);

        await Assert.That(roundedOrigin.Matches(rounded)).IsTrue();
        await Assert.That(carriedOrigin.Matches(carried)).IsTrue();

        bool IsRetainedSection(ProtoEdge candidate) => candidate.Definition?.Sources is { } sources &&
            sources.First.Witness.Face == roundedFace && sources.First.IsOnFace &&
            sources.Second.Witness.Edge == carriedEdge && !sources.Second.Witness.Face.HasValue &&
            Math.Abs(candidate.Interval.Min - CarriedCrossing) < StationSlack &&
            candidate.Curve.Evaluate(candidate.Interval.Min).OffsetFrom(roundedPoint).Length < PositionSlack;
    }

    [Test]
    public async Task Should_cut_the_native_G2_round_by_its_carried_body()
    {
        var rounded = await LoadArchived("rounded");
        var carried = await LoadArchived("carried");
        var roundedOrigin = new OperandSnapshot(rounded);
        var carriedOrigin = new OperandSnapshot(carried);
        const double relativeTolerance = 1e-8;
        var roundedVolume = rounded.GetVolume(relativeTolerance);
        var expected = roundedVolume - carried.GetVolume(relativeTolerance);

        var difference = Brep.Boolean(rounded, carried, BrepBooleanOperation.Difference);
        var validation = difference.CheckBrep(BrepValidationLevel.Full);

        await Assert.That(difference.IsManifoldSolid).IsTrue();
        await Assert.That(validation.GeometryChecked).IsTrue();
        await Assert.That(validation.Findings).IsEmpty();
        await Assert.That(difference.GetVolume(relativeTolerance)).IsEqualTo(expected).Within(relativeTolerance * roundedVolume);
        await Assert.That(roundedOrigin.Matches(rounded)).IsTrue();
        await Assert.That(carriedOrigin.Matches(carried)).IsTrue();
    }

    private static async Task AssertHeldEdgeSplit(ProtoFaceSectionImprint imprint, BrepEdgeId source,
        BrepVertexId vertex, double station)
    {
        var lower = false;
        var upper = false;
        var body = imprint.Body;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var id = new BrepEdgeId(index);
            if (imprint.Edits!.GetEdgeSource(index) != source.Index || body.GetRadialEdgeUses(id).IsEmpty)
                continue;
            var edge = body.GetEdge(id);
            lower |= edge.EndVertex == vertex && Math.Abs(edge.Interval.Max - station) < StationSlack;
            upper |= edge.StartVertex == vertex && Math.Abs(edge.Interval.Min - station) < StationSlack;
        }
        await Assert.That(lower && upper).IsTrue();
    }

    private static bool IsEndpoint(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;

    private static async Task<Brep> LoadArchived(string name) => LegacyBrepFileReader.Read(
        await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", $"issue_18166_g2_round_{name}.smb")),
        LegacyDatabaseEncoding.BinaryLittleEndian);

    private sealed class OperandSnapshot(Brep body)
    {
        private readonly double _tolerance = body.Tolerance;
        private readonly BrepVertex[] _vertices = body.Vertices.ToArray();
        private readonly BrepEdge[] _edges = body.Edges.ToArray();
        private readonly BrepFace[] _faces = body.Faces.ToArray();

        internal bool Matches(Brep operand) => operand.Tolerance == _tolerance &&
            operand.Vertices.SequenceEqual(_vertices) && operand.Edges.SequenceEqual(_edges) &&
            operand.Faces.SequenceEqual(_faces);
    }
}
