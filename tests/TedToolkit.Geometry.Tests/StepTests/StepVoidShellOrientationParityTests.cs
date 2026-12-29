// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs:4183-4294. The certification counter
// is internal. Check the public sides before any later record repair.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepVoidShellOrientationParityTests
{
    [Test]
    [Arguments(1, false, false)]
    [Arguments(5, false, false)]
    [Arguments(1, true, false)]
    [Arguments(1, false, true)]
    public async Task Should_read_the_outer_shell_first_and_each_void_facing_its_own_center(
        int count, bool outwardVoid, bool againstNeighbors)
    {
        double[] centers = count == 1 ? [5] : [1.5, 3.25, 5, 6.75, 8.5];
        var exchange = Boxes(centers, outwardVoid, againstNeighbors);
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var imported = result.Bodies.Single();
        var reader = new StepGeometryReader(exchange);
        reader.ReadSolid(imported.EntityId, out var certified);
        await Assert.That(certified).IsEqualTo(againstNeighbors ? 2 : outwardVoid ? 1 : 0);
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Regions.Length, record.Shells.Length, record.Faces.Length, record.Edges.Length, record.Vertices.Length))
            .IsEqualTo((count + 2, count + 1, 6 * (count + 1), 12 * (count + 1), 8 * (count + 1)));
        await Assert.That(record.Regions[0].Shells.Single()).IsEqualTo(new ShellUseRecord(0, false));
        var material = record.Regions[1];
        await Assert.That(material.IsVoid).IsFalse();
        await Assert.That(material.Shells.Length).IsEqualTo(count + 1);

        // Inspect the raw kernel before standard record import can correct any side.
        var body = BrepConverter.ReadUnorientedKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        for (var i = 0; i <= count; i++)
        {
            await Assert.That(material.Shells[i]).IsEqualTo(new ShellUseRecord(i, i == 0));
            if (i > 0)
            {
                await Assert.That(record.Regions[i + 1].IsVoid).IsTrue();
                await Assert.That(record.Regions[i + 1].Shells.Single()).IsEqualTo(new ShellUseRecord(i, true));
            }

            // Face uses in the pin are the outward material boundary. Reverse the
            // material occurrence to recover that use in the portable region table.
            var materialSide = material.Shells[i];
            var signed = body.GetShellVolumeSign(body.Regions[1].Shells[i]);
            await Assert.That(signed).IsEqualTo(i == 0 ? -1 : 1);
            var center = new Point3d(i == 0 ? 5 : centers[i - 1], 5, 5);
            var shell = record.Shells[i];
            await Assert.That(shell.Faces.Length).IsEqualTo(6);
            foreach (var side in shell.Faces)
            {
                var id = new BrepFaceId(side.Face);
                var domain = record.Faces[side.Face].ModeledDomain!.Value;
                var middle = new Point2d(.5 * (domain.UStart + domain.UEnd), .5 * (domain.VStart + domain.VEnd));
                var point = body.GetFace(id).Plane!.Evaluate(middle.X, middle.Y);
                if (!body.TryGetFaceNormalAtUv(new(id, !(side.IsReversed ^ materialSide.IsReversed)), middle, out var normal))
                    throw new InvalidOperationException("Expected a regular box face.");
                var displacement = i == 0 ? point.OffsetFrom(center) : center.OffsetFrom(point);
                await Assert.That(displacement.Dot(normal.Direction)).IsGreaterThan(0d);
            }
        }

        await Assert.That(body.GetVolume()).IsEqualTo(count == 1 ? 992d : 995d).Within(1e-7);
        await Assert.That(imported.Notes.Contains("solid turned outward: its shells faced inward")).IsFalse();
    }

    // mass/enclosure.rs::a_cell_cap_limits_the_starting_cells_and_the_refinement.
    [Test]
    public async Task Should_count_both_initial_cells_and_cuts_in_the_shell_sign_limit()
    {
        var quarter = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 10, 1e4, 1e4 + .001, 0, 90);
        // The shortest axis is Z. Each cap contributes four single-span
        // sweeps, the four vertical walls contribute zero flux along Z,
        // and each shared edge adds one strip.
        const int start = 2 * 4 + 12;
        var refused = quarter.GetCertifiedVolumeSignWithinCells(start - 1, out var spent);
        await Assert.That(refused).IsEqualTo(BrepVolumeSign.Undecided);
        await Assert.That(spent).IsTrue();

        var partial = quarter.GetCertifiedVolumeSignWithinCells(start + 16, out var cutLimit);
        await Assert.That(partial).IsEqualTo(BrepVolumeSign.Undecided);
        await Assert.That(cutLimit).IsTrue();

        var certified = quarter.GetCertifiedVolumeSignWithinCells(1 << 14, out var full);
        await Assert.That(certified).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(full).IsFalse();
        await Assert.That(quarter.GetCertifiedVolumeSign()).IsEqualTo(certified);
    }

    private static StepExchange Boxes(double[] centers, bool outwardVoid, bool againstNeighbors)
    {
        // Use the two closed boxes from step_voids.stp, keeping the shared edge IDs on each box.
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_voids.stp"));
        var inner = source.IndexOf("/* Box 2 */", StringComparison.Ordinal);
        var next = source.IndexOf("/* Box 3 */", StringComparison.Ordinal);
        var template = source[inner..next];
        var data = new StringBuilder(source[..inner]);
        if (againstNeighbors)
        {
            data.Replace("#10=CLOSED_SHELL('',(#1037,", "#10=CLOSED_SHELL('',(#999,");
            data.AppendLine("#999=ORIENTED_FACE('',*,#1037,.F.);");
        }

        if (!outwardVoid)
        {
            // BoxStyle.flip_faces negates alternate plane normals AND same_sense.
            // That preserves each physical side before the .F. shell wrapper reverses the whole box.
            template = template.Replace("#2005,#5,#1);", "#2005,#6,#1);", StringComparison.Ordinal)
                .Replace("#2002,#1,#3);", "#2002,#2,#3);", StringComparison.Ordinal)
                .Replace("#2004,#2,#4);", "#2004,#1,#4);", StringComparison.Ordinal);
            foreach (var plane in new[] { 2055, 2082, 2103 })
                template = template.Replace($"),#{plane},.T.);", $"),#{plane},.F.);", StringComparison.Ordinal);
        }

        var voids = new List<string>();
        for (var i = 0; i < centers.Length; i++)
        {
            var block = template;
            if (centers.Length == 5)
            {
                // Five unit cubes distributed along X in the 10 mm enclosure.
                for (var k = 0; k < 8; k++)
                {
                    var right = k % 4 is 1 or 2;
                    var x = centers[i] + (right ? .5 : -.5);
                    var y = k % 4 >= 2 ? 5.5 : 4.5;
                    var z = k >= 4 ? 5.5 : 4.5;
                    var start = block.IndexOf($"#{2001 + k}=", StringComparison.Ordinal);
                    var end = block.IndexOf(';', start);
                    var corner = FormattableString.Invariant($"#{2001 + k}=CARTESIAN_POINT('',({x:R},{y:R},{z:R}))");
                    block = block[..start] + corner + block[end..];
                }
            }

            var prefix = i + 2;
            data.Append(block.Replace("#20", $"#{prefix}0", StringComparison.Ordinal)
                .Replace("#21", $"#{prefix}1", StringComparison.Ordinal));
            var shell = 10 * prefix;
            if (outwardVoid)
                voids.Add($"#{shell}");
            else
            {
                data.AppendLine($"#{shell + 1}=ORIENTED_CLOSED_SHELL('',*,#{shell},.F.);");
                voids.Add($"#{shell + 1}");
            }
        }
        data.AppendLine($"#90=BREP_WITH_VOIDS('',#10,({string.Join(",", voids)}));");
        data.AppendLine("ENDSEC;\nEND-ISO-10303-21;");
        return StepPart21.Parse(data.ToString());
    }
}
