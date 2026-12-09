// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the saved convex cylinder from SolidCore gallery case #190.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesRemainingCylinderWallTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_round_a_closed_rim_and_retain_the_cylindrical_band(bool archived)
    {
        var stock = archived ? ReadStock() : BrepConverter.ToRecordWithRadialUses(
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 13, 2));
        var selected = new BrepEdgeId(archived ? 2 : 1);
        var opposite = new BrepEdgeId(archived ? 1 : 0);
        var farCap = archived ? 2 : 1;
        var before = JsonSerializer.Serialize(stock);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetEdge(selected).Curve is HomogeneousBSplineCurve).IsEqualTo(archived);

        if (!BrepOperations.TryRoundSelectedEdges(stock, [new(selected, .5)], out var edited, out var roundFaces))
            throw new InvalidOperationException("The circular round should retain the cylindrical band.");
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(edited, validateTopology: true);
        var report = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((edited.Faces.Length, edited.Edges.Length, edited.Vertices.Length)).IsEqualTo((4, 5, 3));
        var round = roundFaces.Single();
        await Assert.That(round).IsEqualTo(new BrepFaceId(3));

        var torus = (TorusSurfaceRecord)edited.Faces[round.Index].SurfaceLabel!;
        await Assert.That(torus.MajorRadius).IsEqualTo(12.5).Within(1e-9);
        await Assert.That(torus.MinorRadius).IsEqualTo(.5).Within(1e-9);
        await Assert.That(torus.Frame.Origin.Z).IsEqualTo(1.5).Within(1e-9);
        await Assert.That(edited.Faces[0].SurfaceLabel).IsEqualTo(stock.Faces[0].SurfaceLabel);
        var wall = result.GetFace(new(0)).Surface;
        await Assert.That(wall.Evaluate(wall.DomainU.Start, wall.DomainV.Start).Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(wall.Evaluate(wall.DomainU.Start, wall.DomainV.End).Z).IsEqualTo(1.5).Within(1e-9);
        var oldRim = stock.Edges[selected.Index];
        var knots = oldRim.Curve switch
        {
            HomogeneousSplineCurveRecord homogeneous => homogeneous.Knots,
            SplineCurveRecord spline => spline.Knots,
            _ => throw new InvalidOperationException("The original rim must have a held spline form."),
        };
        await Assert.That(edited.Faces[round.Index].Surface!.KnotsU.SequenceEqual(knots)).IsTrue();

        var torusFace = result.GetFace(round);
        var rails = result.GetLoop(torusFace.Loops[0]).Edges.ToArray()
            .Where(use => result.GetEdge(use.Edge) is { StartVertex: { } start, EndVertex: { } end } && start == end).ToArray();
        await Assert.That(rails.Length).IsEqualTo(2);
        foreach (var use in rails)
        {
            var edge = edited.Edges[use.Edge.Index];
            await Assert.That((edge.Start, edge.End)).IsEqualTo((oldRim.Start, oldRim.End));
            await Assert.That(result.TryBoundEdgeTrimGap(use.Edge, 1e-8, out _)).IsTrue();
        }

        var formerSeam = archived ? 0 : 2;
        var axial = edited.Edges[formerSeam];
        await Assert.That(result.TryBoundEdgeTrimGap(new(formerSeam), 1e-8, out _)).IsTrue();
        if (archived)
        {
            var nativeLine = axial.NativeCarrier ?? throw new InvalidOperationException("The shortened seam must retain its native line basis.");
            await Assert.That(nativeLine.Kind).IsEqualTo(NativeEdgeCarrierKind.BareLine);
            await Assert.That(nativeLine.BareLineBasis).IsEqualTo(stock.Edges[formerSeam].NativeCarrier!.BareLineBasis);
            await Assert.That(axial.Start).IsEqualTo(0d);
            await Assert.That(axial.End).IsEqualTo(1.5).Within(1e-9);
            var seamUses = result.GetRadialEdgeUses(new(formerSeam)).ToArray();
            await Assert.That(seamUses.Length).IsEqualTo(2);
            foreach (var use in seamUses)
            {
                var saved = edited.Loops[edited.Faces[use.Face.Index].Loops[use.LoopIndex]].Trims[use.TrimIndex];
                var loop = result.GetFace(use.Face).Loops[use.LoopIndex];
                var trim = result.GetLoopTrim(new(use.Face, false), loop, use.TrimIndex);
                await Assert.That(saved.ParameterCurve is SplineCurve2dRecord { Degree: 1 } && saved.ParameterInterval is null).IsTrue();
                await Assert.That(trim.ParameterCurve is BSplineCurve2d uv && uv.DomainStart == axial.Start && uv.DomainEnd == axial.End)
                    .IsTrue();
            }
            var movedRim = (CircleRecord)edited.Edges[selected.Index].CurveLabel!;
            var namedRim = (CircleRecord)oldRim.CurveLabel!;
            await Assert.That((movedRim.XAxis, movedRim.YAxis)).IsEqualTo((namedRim.XAxis, namedRim.YAxis));
        }

        var retained = edited.Edges[opposite.Index];
        var reference = stock.Edges[opposite.Index];
        await Assert.That((retained.Start, retained.End, retained.StartVertex, retained.EndVertex, retained.Tolerance))
            .IsEqualTo((reference.Start, reference.End, reference.StartVertex, reference.EndVertex, reference.Tolerance));
        await Assert.That(JsonSerializer.Serialize(retained.Curve)).IsEqualTo(JsonSerializer.Serialize(reference.Curve));
        await Assert.That(retained.CurveLabel).IsEqualTo(reference.CurveLabel);
        await Assert.That(JsonSerializer.Serialize(edited.Faces[farCap])).IsEqualTo(JsonSerializer.Serialize(stock.Faces[farCap]));
        await Assert.That(JsonSerializer.Serialize(edited.Loops[edited.Faces[farCap].Loops[0]]))
            .IsEqualTo(JsonSerializer.Serialize(stock.Loops[stock.Faces[farCap].Loops[0]]));
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);

        // Integrate the R13 cylindrical band and the quarter torus from its lower rail to the cap.
        const double stockRadius = 13;
        const double band = 1.5;
        const double major = 12.5;
        const double minor = .5;
        var expectedVolume = Math.PI * (stockRadius * stockRadius * band +
            minor * (major * major + Math.PI / 2 * major * minor + 2d / 3 * minor * minor));
        var expectedArea = Math.PI * (stockRadius * stockRadius + major * major) +
            Math.Tau * (stockRadius * band + minor * (Math.PI / 2 * major + minor));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-6);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expectedArea).Within(1e-6);
    }

    [Test]
    public async Task Should_retain_metadata_with_unambiguous_topology_origins()
    {
        var stock = ReadStock();
        var rim = stock.Edges[2];
        var anchor = rim.StartVertex!.Value;
        var wall = stock.Faces[0] with { Tolerance = 2e-7, MassAttribute = new(.002, .3) };
        var cap = stock.Faces[1] with { Tolerance = 4e-7, MassAttribute = new(.003, .4) };
        var edgedRim = rim with { Tolerance = 3e-7 };
        var vertex = stock.Vertices[anchor] with { Tolerance = 5e-7 };
        var authored = stock with
        {
            Faces = stock.Faces.SetItem(0, wall).SetItem(1, cap),
            Edges = stock.Edges.SetItem(2, edgedRim),
            Vertices = stock.Vertices.SetItem(anchor, vertex),
        };
        authored.ValidateTopology(requireMatchingTrimParameters: true);
        if (!BrepOperations.TryRoundSelectedEdges(authored, [new(new(2), .5)], out var changed, out _))
            throw new InvalidOperationException("Unambiguous face metadata and topology zones can follow the edit.");
        changed.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((changed.Faces[0].Tolerance, changed.Faces[0].MassAttribute)).IsEqualTo((wall.Tolerance, wall.MassAttribute));
        await Assert.That((changed.Faces[1].Tolerance, changed.Faces[1].MassAttribute)).IsEqualTo((cap.Tolerance, cap.MassAttribute));
        await Assert.That((changed.Edges[2].Tolerance, changed.Edges[2].StartVertex)).IsEqualTo((edgedRim.Tolerance, edgedRim.StartVertex));
        await Assert.That(changed.Vertices[anchor].Tolerance).IsEqualTo(vertex.Tolerance);
        await Assert.That(JsonSerializer.Serialize(changed.Edges[1].Curve)).IsEqualTo(JsonSerializer.Serialize(stock.Edges[1].Curve));
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_mass_on_a_split_rim_or_vertex(bool edgeMass)
    {
        var stock = ReadStock();
        var mass = new MassAttributeRecord(.002, .3);
        var oldRim = stock.Edges[2];
        var anchor = oldRim.StartVertex!.Value;
        var attributed = edgeMass
            ? stock with { Edges = stock.Edges.SetItem(2, oldRim with { MassAttribute = mass }) }
            : stock with { Vertices = stock.Vertices.SetItem(anchor, stock.Vertices[anchor] with { MassAttribute = mass }) };
        attributed.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(attributed, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(attributed, [new(new(2), .5)], out var result, out var faces)).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_keep_selection_and_cancellation_checks_for_circular_rims()
    {
        var stock = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        var top = new BrepEdgeRound(new(2), .5);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [], out var result, out var roundFaces)).IsFalse();
        await Assert.That(result is null && roundFaces.IsEmpty).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [top, top], out result, out roundFaces)).IsFalse();
        await Assert.That(result is null && roundFaces.IsEmpty).IsTrue();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(stock, [new(new(3), .5)], out _, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(stock, [new(new(2), 0)], out _, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(stock, [top], out _, out _, new(canceled: true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    private static BrepRecord ReadStock()
    {
        const string name = "190-fillet-rim-as-tall-as-wall.bodies.json.gz";
        const string hash = "883C9020A8497FCDB54E90E045FE319D524AB44CF77EB3632E40EACE95015FA6";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The saved #190 disk differs from the pinned archive.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b2"));
    }
}
