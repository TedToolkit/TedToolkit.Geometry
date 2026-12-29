// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts an_inside_out_closed_solid_is_imported_facing_out in SolidCraft STEP import tests (#21738).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepInsideOutShellTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_import_the_same_outward_box_when_all_face_and_bound_senses_are_reversed(bool inward)
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30));
        var source = StepPartWriter.Write([new(record, "box")]).Text;
        if (inward)
        {
            var (reversed, flipped) = ReverseFaceAndBoundSenses(source);
            await Assert.That(flipped).IsEqualTo(12);
            source = reversed;
        }

        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(source));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        await Assert.That(result.Bodies.Length).IsEqualTo(1);
        var imported = result.Bodies[0];
        // Reversing both flags keeps the UV winding. Only the consistently
        // inward outer shell may receive the stage-13 orientation note.
        if (inward)
            await Assert.That(imported.Notes.Single()).IsEqualTo("solid turned outward: its shells faced inward");
        else
            await Assert.That(imported.Notes.IsEmpty).IsTrue();
        imported.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(imported.FindTopologyIssues().IsEmpty).IsTrue();

        var body = BrepConverter.ToKernel(imported.Record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        var measured = BrepOperations.Measure(imported.Record);
        await Assert.That(Math.Abs(measured.Volume / 6000 - 1)).IsLessThan(1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(2200).Within(1e-8);
        await Assert.That(body.ClassifyPoint(new(5, 10, 15)).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(50, 10, 15)).Region).IsEqualTo(new BrepRegionId(0));
    }

    private static (string Reversed, int Count) ReverseFaceAndBoundSenses(string source)
    {
        var rows = source.Replace("\r\n", "\n", StringComparison.Ordinal).Split('\n');
        var count = 0;
        for (var i = 0; i < rows.Length; i++)
        {
            var row = rows[i];
            if (!row.Contains("ADVANCED_FACE(", StringComparison.Ordinal) &&
                !row.Contains("FACE_OUTER_BOUND(", StringComparison.Ordinal) &&
                !row.Contains("FACE_BOUND(", StringComparison.Ordinal))
                continue;
            if (row.EndsWith(".T.);", StringComparison.Ordinal))
                rows[i] = row[..^5] + ".F.);";
            else if (row.EndsWith(".F.);", StringComparison.Ordinal))
                rows[i] = row[..^5] + ".T.);";
            else
                continue;
            count++;
        }

        return (string.Join('\n', rows), count);
    }
}
