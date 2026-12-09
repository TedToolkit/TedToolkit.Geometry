// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/tests.rs::a_wire_edge_two_shells_list_is_refused.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrShellWireWriterTests
{
    private const string Prefix = "toolkit:wire";
    private const string WireId = Prefix + ":edge#24";

    /// <summary>Writes two open face shells in one region when an edge owned by one shell joins their vertices.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_one_owned_wire_and_group_the_touching_sheets(bool documentWriter)
    {
        var source = OpenBoxes(1);
        var bytes = documentWriter ? CadIrGeometryWriter.WriteBodies([new(source, Prefix)]) : CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = JsonNode.Parse(bytes)!["model"]!;
        var body = model["bodies"]!.AsArray().Single()!;
        var region = model["regions"]!.AsArray().Single()!;
        var shells = model["shells"]!.AsArray();
        var first = shells[0]!["members"]!.AsArray();
        var second = shells[1]!["members"]!.AsArray();

        await Assert.That(body["kind"]!.GetValue<string>()).IsEqualTo("sheet");
        await Assert.That(body["regions"]!.AsArray().Single()!.GetValue<string>()).IsEqualTo(Prefix + ":region#0");
        await Assert.That(region["shells"]!.AsArray().Select(id => id!.GetValue<string>())
            .SequenceEqual([Prefix + ":shell#0", Prefix + ":shell#1"])).IsTrue();
        await Assert.That((shells.Count, model["faces"]!.AsArray().Count, model["edges"]!.AsArray().Count,
            model["vertices"]!.AsArray().Count, model["coedges"]!.AsArray().Count)).IsEqualTo((2, 10, 25, 16, 40));
        await Assert.That(first.Take(5).All(member => member!["kind"]!.GetValue<string>() == "face")).IsTrue();
        await Assert.That(first.Count).IsEqualTo(6);
        await Assert.That(first[5]!["kind"]!.GetValue<string>()).IsEqualTo("wire_edge");
        await Assert.That(first[5]!["id"]!.GetValue<string>()).IsEqualTo(WireId);
        await Assert.That(second.Count).IsEqualTo(5);
        await Assert.That(second.All(member => member!["kind"]!.GetValue<string>() == "face")).IsTrue();
        await Assert.That(model["coedges"]!.AsArray().Any(coedge => coedge!["edge"]!.GetValue<string>() == WireId)).IsFalse();

        var wire = model["edges"]!.AsArray().Single(edge => edge!["id"]!.GetValue<string>() == WireId)!;
        var carrier = wire["carrier"]!;
        var curveId = carrier["curve"]!.GetValue<string>();
        var curve = model["curves"]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == curveId)!["geometry"]!;
        await Assert.That(wire["start"]!.GetValue<string>()).IsEqualTo(Prefix + ":vertex#0");
        await Assert.That(wire["end"]!.GetValue<string>()).IsEqualTo(Prefix + ":vertex#8");
        await Assert.That(wire["tolerance"]!.GetValue<double>()).IsEqualTo(1e-6);
        await Assert.That(curve["kind"]!.GetValue<string>()).IsEqualTo("line");
        await Assert.That(carrier["param_range"]!.AsArray().Select(t => t!.GetValue<double>()).SequenceEqual([0d, 5d])).IsTrue();

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var restored = imported.Regions.Single();
        await Assert.That(restored.OmittedShellMembers.Single()).IsEqualTo(
            new CadIrOmittedShellMember(Prefix + ":shell#0", WireId, CadIrOmittedShellMemberKind.WireEdge));
        var sheets = BrepConverter.ToKernel(restored.Record, validateTopology: true);
        await Assert.That((restored.Record.Shells.Length, sheets.Faces.Length, sheets.Edges.Length, sheets.Vertices.Length))
            .IsEqualTo((2, 10, 24, 16));
        await Assert.That(sheets.GetSurfaceArea(1e-8)).IsEqualTo(10).Within(1e-8);
    }

    /// <summary>Refuses a bridge edge listed by both otherwise valid open face shells.</summary>
    [Test]
    public async Task Should_refuse_a_wire_listed_by_two_shells()
    {
        var source = OpenBoxes(2);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(() => CadIrGeometryWriter.WriteBody(source, Prefix)).Throws<ArgumentException>();
    }

    /// <summary>Writes separate CADIR regions when the open shells share no topological vertex.</summary>
    [Test]
    public async Task Should_keep_the_two_sheets_separate_without_the_wire()
    {
        using var document = JsonDocument.Parse(CadIrGeometryWriter.WriteBody(OpenBoxes(0), Prefix));
        var model = document.RootElement.GetProperty("model");
        await Assert.That(model.GetProperty("regions").GetArrayLength()).IsEqualTo(2);
        await Assert.That(model.GetProperty("edges").GetArrayLength()).IsEqualTo(24);
    }

    /// <summary>Retains the format restrictions for STEP and for a CADIR shell containing only a wire.</summary>
    [Test]
    public async Task Should_refuse_a_step_wire_and_a_cadir_wire_only_shell()
    {
        var attached = OpenBoxes(1);
        var step = new StepGeometryWriter(new StepPart21Writer());
        await Assert.That(() => step.AddBrep(attached)).Throws<NotSupportedException>();

        var detached = attached with
        {
            Shells = [attached.Shells[0] with { WireEdges = [] }, attached.Shells[1], new([], [24])],
            Regions = [new(true, false, [new(0, false), new(1, false), new(2, false)])],
        };
        detached.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(() => CadIrGeometryWriter.WriteBody(detached, Prefix)).Throws<NotSupportedException>();
    }

    private static BrepRecord OpenBoxes(int owners)
    {
        var left = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1));
        var right = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(5, 0, 0)), 1, 1, 1));
        var vertices = left.Vertices.AddRange(right.Vertices);
        var edges = left.Edges.Select(edge => edge with { Uses = null }).Concat(right.Edges.Select(edge => edge with
        {
            StartVertex = edge.StartVertex + 8, EndVertex = edge.EndVertex + 8, Uses = null,
        }));
        var loops = left.Faces.Take(5).Select(face => left.Loops[face.Loops.Single()]).Concat(
            right.Faces.Take(5).Select(face => new LoopRecord([.. right.Loops[face.Loops.Single()].Trims.Select(
                trim => trim with { Edge = trim.Edge + 12 })])));
        var faces = left.Faces.Take(5).Concat(right.Faces.Take(5)).Select((face, i) => face with { Loops = [i] });
        var shells = new[]
        {
            new ShellRecord([.. left.Shells[0].Faces.Where(use => use.Face < 5)], owners > 0 ? [24] : []),
            new ShellRecord([.. right.Shells[0].Faces.Where(use => use.Face < 5).Select(use => use with { Face = use.Face + 5 })],
                owners > 1 ? [24] : []),
        };
        if (owners > 0)
            edges = edges.Append(new EdgeRecord(new SegmentRecord(vertices[0].Point, vertices[8].Point), 0, 1, 0, 8, false, null)
                { Tolerance = 1e-6, Uses = [] });
        return new(BrepRecord.CurrentVersion, vertices, [.. edges], [.. loops], [.. faces], [.. shells],
            [new(true, false, [new(0, false), new(1, false)])]);
    }
}
