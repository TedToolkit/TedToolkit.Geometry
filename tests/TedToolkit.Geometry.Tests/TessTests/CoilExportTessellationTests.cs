// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the export case of solidcore-tess/src/mesher/tests.rs::the_spline_coil_keeps_its_triangles.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CoilExportTessellationTests
{
    private const double ModelSize = 57.114768780595725;
    private static readonly BrepTessellationOptions Options = new(MeshTolerance.ForExportSize(ModelSize).Chord)
    {
        UseFaceSizing = true,
        UseStructuredFaceGrids = true,
        IncludeCornerNormals = true,
    };

    /// <summary>Retains the rational wall and both caps when its native seam spills past the longitudinal endpoint by roundoff.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_all_coil_faces_at_export_tolerance(bool strict)
    {
        var record = ReadCoil();
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        var loop = source.GetFace(new(0)).Loops[0];
        var seam = source.GetLoopTrim(new(new(0), false), loop, 1);
        await Assert.That(source.EvaluateParameterTrim(seam with { IsReversed = false }, 0).X).IsLessThan(0d);

        var mesh = strict ? BrepTessellator.TessellateAll(record, Options) : BrepTessellator.TessellateAvailable(record, Options);

        await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.GetFacesWithTriangles(3).All(covered => covered)).IsTrue();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.FaceRefinementLimits.IsEmpty).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await CheckSharedIncidence(record, mesh);
    }

    /// <summary>Bisections on the shared rim remove the fold and measured adaptive chord residual with all face incidences intact.</summary>
    [Test]
    public async Task Should_split_the_shared_coil_rim_to_remove_its_fold_and_chord_residual()
    {
        var record = ReadCoil();
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(MeshTolerance.ForExportSize(ModelSize).Chord)
        {
            UseFaceSizing = true,
            RefineSurfaceInterior = true,
            IncludeCornerNormals = true,
        });

        await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.GetFacesWithTriangles(3).All(covered => covered)).IsTrue();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await CheckSharedIncidence(record, mesh);

        // The fold and residual occur at distinct spans on the authored edge's parameter clock.
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        var rim = source.GetEdge(new(0)).Curve;
        foreach (var parameter in new[] { 91.5137855152372, 34.44067196810002 })
        {
            var expected = rim.Evaluate(parameter);
            await Assert.That(mesh.EdgeVertices[0].Count(index => Position(index).OffsetFrom(expected).Length < 1e-8)).IsEqualTo(1);
        }

        var nonpositive = 0;
        var unknown = 0;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            if (mesh.CornerNormals[i] is not { A: { } a, B: { } b, C: { } c })
            {
                unknown++;
                continue;
            }
            var origin = Position(triangle.A);
            var cross = Position(triangle.B).OffsetFrom(origin).Cross(Position(triangle.C).OffsetFrom(origin));
            if (!(cross.Dot(new(a.X + b.X + c.X, a.Y + b.Y + c.Y, a.Z + b.Z + c.Z)) > 0))
                nonpositive++;
        }
        await Assert.That(unknown).IsEqualTo(0);
        await Assert.That(nonpositive).IsEqualTo(0);

        await Assert.That(mesh.FaceRefinementLimits.IsEmpty).IsTrue();

        Point3d Position(int index)
        {
            var vertex = mesh.Vertices[index];
            return new(vertex.X, vertex.Y, vertex.Z);
        }
    }

    private static async Task CheckSharedIncidence(BrepRecord record, BrepMesh mesh)
    {
        var ownership = new Dictionary<(int, int), List<int>>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var expected = record.Edges[i].Uses!.Value.Select(use => use.Face).Order().ToArray();
            var samples = mesh.EdgeVertices[i];
            await Assert.That(samples.Length).IsGreaterThan(2);
            await Assert.That(Enumerable.Range(1, samples.Length - 1).All(j =>
                ownership.TryGetValue(Key(samples[j - 1], samples[j]), out var owners) &&
                owners.Order().SequenceEqual(expected))).IsTrue().Because($"Shared edge {i} keeps its original face incidences.");
        }

        void Add(int a, int b, int face)
        {
            var side = Key(a, b);
            if (!ownership.TryGetValue(side, out var owners))
                ownership.Add(side, owners = []);
            owners.Add(face);
        }
    }

    /// <summary>Refuses an actually out-of-range coil seam trim and keeps the two unaffected caps.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_caps_when_the_wall_trim_exceeds_endpoint_roundoff(bool adaptive)
    {
        var record = ReadCoil();
        var id = record.Faces[0].Loops[0];
        var loop = record.Loops[id];
        var trim = loop.Trims[1];
        var curve = (SplineCurve2dRecord)trim.ParameterCurve;
        var moved = curve with { Controls = curve.Controls.SetItem(0, curve.Controls[0] with { X = -0.01 }) };
        record = record with { Loops = record.Loops.SetItem(id,
            loop with { Trims = loop.Trims.SetItem(1, trim with { ParameterCurve = moved }) }) };
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var options = adaptive ? new BrepTessellationOptions(Options.ChordTolerance)
        {
            UseFaceSizing = true,
            RefineSurfaceInterior = true,
            IncludeCornerNormals = true,
        } : Options;
        var mesh = BrepTessellator.PrepareAvailable(record, options).Evaluate();

        var refusal = mesh.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Edge).IsEqualTo((int?)1);
        await Assert.That(refusal.Reason.Contains("could not be evaluated", StringComparison.Ordinal)).IsTrue();
        await Assert.That(mesh.GetFacesWithTriangles(3).SequenceEqual([false, true, true])).IsTrue();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeVertices.All(samples => !samples.IsEmpty)).IsTrue();
    }

    /// <summary>Limits new endpoint snapping even when a chart origin greatly exceeds the local span.</summary>
    [Test]
    public async Task Should_keep_a_representable_overrun_on_a_large_narrow_chart()
    {
        const double largeOrigin = 1e16;
        var domain = new Bounds2d(largeOrigin, 0, largeOrigin + 32, 1);
        var outside = Math.BitDecrement(largeOrigin);

        var observed = SurfaceChartPoles.ClampEndpointRoundoff(new(outside, -.5 * Math.ScaleB(1d, -52)), domain);

        await Assert.That(observed.X).IsEqualTo(outside);
        await Assert.That(observed.Y).IsEqualTo(0d);
        await Assert.That(SurfaceChartPoles.BoundedEndpointRoundoff(domain.U, 2))
            .IsLessThan(largeOrigin - outside);
    }

    private static (int, int) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));

    private static BrepRecord ReadCoil()
    {
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "smlib_coil_lower_half.json.gz"));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
