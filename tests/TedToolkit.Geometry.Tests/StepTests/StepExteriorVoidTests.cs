// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tetrahedron_with_doubled_voids and its three cases in solidcore-step/src/topology_tests.rs.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepExteriorVoidTests
{
    /// <summary>Recovers doubled exterior facets without joining their edges or including an unrelated interior shell.</summary>
    [Test]
    [Arguments(0, 5)]
    [Arguments(1, 5)]
    [Arguments(2, 6)]
    public async Task Should_keep_exterior_doubled_voids_as_independent_facets(int scenario, int facetCount)
    {
        var (exchange, id) = TetrahedronWithDoubledVoids(scenario);
        var direct = new StepGeometryReader(exchange).ReadSolid(id);
        var file = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(file.Failures).IsEmpty();
        var imported = file.Bodies.Single();
        await Assert.That(imported.FaceOrigins.Length).IsEqualTo(facetCount);
        await Assert.That(imported.Notes).Contains("doubled void shells outside the outer shell are kept as open surfaces");

        foreach (var record in new[] { direct, imported.Record })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That((record.Regions.Length, record.Shells.Length, record.Faces.Length, record.Edges.Length,
                record.Vertices.Length)).IsEqualTo((1, facetCount, facetCount, 3 * facetCount, 3 * facetCount));
            var kernel = BrepConverter.ToKernel(record);
            await Assert.That(kernel.GetMaterialCensus()).IsEqualTo((0, 0));
            await Assert.That(kernel.GetRegion(new(0)).IsExterior).IsTrue();
            await Assert.That(kernel.Shells.Length).IsEqualTo(facetCount);
            for (var i = 0; i < facetCount; i++)
            {
                var shell = new BrepShellId(i);
                await Assert.That(kernel.IsClosedShell(shell)).IsFalse();
                await Assert.That(kernel.GetMatedShells(shell)).IsEquivalentTo(new[] { shell });
            }
            await Assert.That(record.Vertices.Min(vertex => vertex.Point.Z)).IsEqualTo(0);
            await Assert.That(record.Vertices.Any(vertex => vertex.Point.Z == 11)).IsFalse();
            if (scenario == 2)
                await Assert.That(record.Vertices.Any(vertex => vertex.Point == new Coordinate3(8, 6, 14))).IsTrue();

            var addedArea = scenario == 2 ? Math.Sqrt(201) + 4 * Math.Sqrt(3) : 6;
            await Assert.That(BrepOperations.Measure(record).SurfaceArea)
                .IsEqualTo(150 + 50 * Math.Sqrt(3) + addedArea).Within(1e-10);
        }
    }

    private static (StepExchange Exchange, ulong Id) TetrahedronWithDoubledVoids(int scenario)
    {
        Coordinate3[] positions =
        [
            new(0, 0, 10), new(10, 0, 10), new(0, 10, 10), new(0, 0, 20),
            new(1, 1, 0), new(4, 1, 0), new(1, 5, 0), new(1, 1, 11),
            new(2, 1, 11), new(1, 2, 11), new(4, 6, 10), new(6, 4, 10),
            new(5, 6, 0), new(8, 6, 14),
        ];
        var source = new StringBuilder("ISO-10303-21;DATA;");
        ulong next = 0;
        var points = Array.ConvertAll(positions, point => Add($"CARTESIAN_POINT('',({Coordinates(point)}))"));
        var outer = Add($"CLOSED_SHELL('',({Refs([
            Triangle(0, 2, 1, new(0, 0, -1)),
            Triangle(0, 1, 3, new(0, -1, 0)),
            Triangle(0, 3, 2, new(-1, 0, 0)),
            Triangle(1, 2, 3, new(1, 1, 1)),
        ])}))");
        ulong[] voids = scenario switch
        {
            0 => [DoubledVoid(4, 5, 6, new(0, 0, 1))],
            1 => [DoubledVoid(4, 5, 6, new(0, 0, 1)), DoubledVoid(7, 8, 9, new(0, 0, 1))],
            _ => [DoubledVoid(10, 11, 13, new(-8, -8, 8)), DoubledVoid(7, 8, 9, new(0, 0, 1)),
                DoubledVoid(10, 11, 12, new(20, 20, 2))],
        };
        var body = Add($"BREP_WITH_VOIDS('',#{outer},({Refs(voids)}))");
        source.Append("ENDSEC;END-ISO-10303-21;");
        return (StepPart21.Parse(source.ToString()), body);

        ulong Add(string entity)
        {
            var id = ++next;
            source.Append('#').Append(id).Append('=').Append(entity).Append(';');
            return id;
        }

        ulong Triangle(int a, int b, int c, Coordinate3 normal)
        {
            var loop = Add($"POLY_LOOP('',({Refs([points[a], points[b], points[c]])}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
            var direction = Add($"DIRECTION('',({Coordinates(normal)}))");
            var first = positions[a];
            var second = positions[b];
            var edge = Add($"DIRECTION('',({Coordinates(new(second.X - first.X, second.Y - first.Y, second.Z - first.Z))}))");
            var frame = Add($"AXIS2_PLACEMENT_3D('',#{points[a]},#{direction},#{edge})");
            var plane = Add($"PLANE('',#{frame})");
            return Add($"FACE_SURFACE('',(#{bound}),#{plane},.T.)");
        }

        ulong DoubledVoid(int a, int b, int c, Coordinate3 normal)
        {
            var front = Triangle(a, b, c, normal);
            var back = Triangle(a, c, b, new(-normal.X, -normal.Y, -normal.Z));
            var shell = Add($"CLOSED_SHELL('',(#{front},#{back}))");
            return Add($"ORIENTED_CLOSED_SHELL('',*,#{shell},.F.)");
        }

        static string Coordinates(Coordinate3 point) => FormattableString.Invariant($"{point.X:F1},{point.Y:F1},{point.Z:F1}");
        static string Refs(ulong[] ids) => string.Join(",", ids.Select(id => $"#{id}"));
    }
}
