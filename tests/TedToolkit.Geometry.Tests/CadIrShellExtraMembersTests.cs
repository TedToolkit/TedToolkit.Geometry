// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/tests.rs::a_shells_wire_edge_and_free_vertex_are_noted_and_its_faces_kept.

using System.Runtime.InteropServices;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrShellExtraMembersTests
{
    private const string Prefix = "toolkit:extras";

    /// <summary>Imports the cube's complete closed shell and separately reports both lower-dimensional members.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_every_face_when_the_shell_also_names_wire_members(bool recoverFaces)
    {
        var baseline = CadIrGeometryReader.ReadBodies(Cube()).Regions.Single();
        var (document, wire, vertex) = CubeWithExtras();
        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var original = bytes.ToArray();
        var read = recoverFaces ? CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes) : CadIrGeometryReader.ReadBodies(bytes);

        await Assert.That(read.Failures.IsEmpty).IsTrue();
        await Assert.That(read.Regions.Length).IsEqualTo(1);
        var imported = read.Regions.Single();
        await Assert.That(imported.OmittedFaces.IsEmpty).IsTrue();
        await Assert.That(imported.OmittedShellMembers.SequenceEqual(new[] { wire, vertex })).IsTrue();
        await Assert.That(baseline.OmittedShellMembers.IsEmpty).IsTrue();
        await Assert.That(imported.FaceOrigins.SequenceEqual(baseline.FaceOrigins)).IsTrue();
        imported.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(imported.Record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(1000).Within(1e-8);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.GetRadialEdgeUses(new(i)).Length).IsEqualTo(2);
        await Assert.That(original.SequenceEqual(bytes)).IsTrue();
    }

    /// <summary>Reports each shell member once when a failed carrier causes face recovery to retry the region.</summary>
    [Test]
    public async Task Should_report_wire_members_once_after_recovering_an_unsupported_face()
    {
        var (document, wire, vertex) = CubeWithExtras();
        var model = document["model"]!;
        var face = model["faces"]![0]!;
        var surfaceId = face["surface"]!.GetValue<string>();
        var surface = model["surfaces"]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == surfaceId)!;
        surface["geometry"] = new JsonObject { ["kind"] = "unknown" };
        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);

        var strict = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        await Assert.That(strict.Failures.Length).IsEqualTo(1);

        var read = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
        await Assert.That(read.Failures.IsEmpty).IsTrue();
        var imported = read.Regions.Single();
        await Assert.That(imported.OmittedFaces.Single().FaceId).IsEqualTo(face["id"]!.GetValue<string>());
        await Assert.That(imported.OmittedShellMembers.SequenceEqual(new[] { wire, vertex })).IsTrue();
        await Assert.That(imported.Record.Faces.Length).IsEqualTo(5);
        imported.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(imported.Record, validateTopology: true).IsManifoldSolid).IsFalse();
    }

    /// <summary>Reports authored diagnostic references without requiring their unused target geometry.</summary>
    [Test]
    public async Task Should_report_unresolved_wire_and_vertex_references_as_omissions()
    {
        var (document, wire, vertex) = CubeWithExtras(includeTargets: false);
        var read = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(read.Failures.IsEmpty).IsTrue();
        var imported = read.Regions.Single();
        await Assert.That(imported.OmittedShellMembers.SequenceEqual(new[] { wire, vertex })).IsTrue();
        await Assert.That(imported.Record.Faces.Length).IsEqualTo(6);
    }

    /// <summary>Reuses the immutable omission array when the source references the same region twice.</summary>
    [Test]
    public async Task Should_reuse_shell_notes_for_repeated_region_references()
    {
        var (document, wire, vertex) = CubeWithExtras();
        var regions = document["model"]!["bodies"]![0]!["regions"]!.AsArray();
        regions.Add(regions[0]!.GetValue<string>());

        var read = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(read.Failures.IsEmpty).IsTrue();
        await Assert.That(read.Regions.Length).IsEqualTo(2);
        var first = read.Regions[0].OmittedShellMembers;
        var repeat = read.Regions[1].OmittedShellMembers;
        await Assert.That(first.SequenceEqual(new[] { wire, vertex })).IsTrue();
        await Assert.That(ImmutableCollectionsMarshal.AsArray(repeat)).IsSameReferenceAs(ImmutableCollectionsMarshal.AsArray(first));
    }

    /// <summary>Refuses unknown member kinds and shells without authored faces.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_still_refuse_an_unsupported_shell_membership(bool onlyWire)
    {
        var (document, wire, _) = CubeWithExtras();
        var members = document["model"]!["shells"]![0]!["members"]!.AsArray();
        if (onlyWire)
            members.Clear();
        members.Add(new JsonObject { ["kind"] = onlyWire ? "wire_edge" : "unrecognized", ["id"] = wire.MemberId });
        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var read = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
        await Assert.That(read.Regions.IsEmpty).IsTrue();
        var message = read.Failures.Single().Message;
        await Assert.That(message).Contains(onlyWire ? "no face members" : "'unrecognized' is unsupported");
    }

    private static (JsonNode Document, CadIrOmittedShellMember Wire, CadIrOmittedShellMember Vertex) CubeWithExtras(bool includeTargets = true)
    {
        var document = JsonNode.Parse(Cube())!;
        var model = document["model"]!;
        var shell = model["shells"]!.AsArray().Single()!;
        var shellId = shell["id"]!.GetValue<string>();
        var members = shell["members"]!.AsArray();
        var wireId = Prefix + ":edge#12";
        var vertexId = includeTargets ? model["vertices"]![0]!["id"]!.GetValue<string>() : Prefix + ":vertex#8";
        if (includeTargets)
        {
            var edges = model["edges"]!.AsArray();
            var wire = edges[0]!.DeepClone();
            wire["id"] = wireId;
            edges.Add(wire);
        }
        members.Add(new JsonObject { ["kind"] = "wire_edge", ["id"] = wireId });
        members.Add(new JsonObject { ["kind"] = "free_vertex", ["id"] = vertexId });
        return (document, new(shellId, wireId, CadIrOmittedShellMemberKind.WireEdge),
            new(shellId, vertexId, CadIrOmittedShellMemberKind.FreeVertex));
    }

    private static byte[] Cube() => CadIrGeometryWriter.WriteBody(
        BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10)), Prefix);
}
