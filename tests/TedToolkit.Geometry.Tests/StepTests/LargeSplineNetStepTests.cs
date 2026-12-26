// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class LargeSplineNetStepTests
{
    [Test]
    public async Task Should_import_a_520_by_520_spline_net_with_every_control_point()
    {
        // SolidCore solidcore-step/src/topology_tests.rs::
        // a_spline_surface_of_520_by_520_control_points_is_taken_whole.
        const int count = 520;
        var (exchange, id) = ReadGrid(count, count, distinctPoints: true);
        var record = new StepGeometryRecordReader(exchange).ReadSplineSurface(id);
        await Assert.That(record.CountU).IsEqualTo(count);
        await Assert.That(record.CountV).IsEqualTo(count);
        await Assert.That(record.ControlPoints.Length).IsEqualTo(count * count);
        await Assert.That(record.ControlPoints[211 * count + 143]).IsEqualTo(new Coordinate3(211, 143, 0));
        await Assert.That(record.ControlPoints[^1]).IsEqualTo(new Coordinate3(519, 519, 0));

        var surface = (BSplineSurface)new StepGeometryReader(exchange).ReadSurface(id);
        await Assert.That(surface.ControlPointCountU).IsEqualTo(count);
        await Assert.That(surface.ControlPointCountV).IsEqualTo(count);
        await Assert.That(surface.ControlPoints[^1]).IsEqualTo(new Point3d(519, 519, 0));
        await Assert.That(surface.Evaluate(1, 1)).IsEqualTo(new Point3d(519, 519, 0));
    }

    [Test]
    public async Task Should_preserve_the_STEP_readers_million_point_limit()
    {
        // solidcore-step/src/topology_tests.rs::a_spline_surface_past_the_readers_point_bound_is_refused.
        // All grid slots are present, but refer to one instance so the rejection test
        // does not need to allocate a million independent coordinate entities.
        var (exchange, id) = ReadGrid(1001, 1000, distinctPoints: false);
        var reader = new StepGeometryRecordReader(exchange);
        await Assert.That(() => reader.ReadSplineSurface(id)).Throws<StepGeometryDataException>();
        var converter = new StepGeometryReader(exchange);
        await Assert.That(() => converter.ReadSurface(id)).Throws<StepGeometryException>();
    }

    private static (StepExchange Exchange, ulong Surface) ReadGrid(int countU, int countV, bool distinctPoints)
    {
        var writer = new StepPart21Writer();
        var rows = new StepParameter[countU];
        if (distinctPoints)
        {
            for (var u = 0; u < countU; u++)
            {
                var references = new StepParameter[countV];
                for (var v = 0; v < countV; v++)
                    references[v] = new Reference(AddPoint(u, v));
                rows[u] = new List([.. references]);
            }
        }
        else
        {
            var reference = new Reference(AddPoint(0, 0));
            var references = new StepParameter[countV];
            Array.Fill(references, reference);
            Array.Fill(rows, new List([.. references]));
        }
        var unknown = new Enumeration("U");
        var unspecified = new Enumeration("UNSPECIFIED");
        var id = writer.AddDistinct("B_SPLINE_SURFACE_WITH_KNOTS", new Text(""), new Integer(1), new Integer(1),
            new List([.. rows]), unspecified, unknown, unknown, unknown,
            Multiplicities(countU), Multiplicities(countV), Knots(countU), Knots(countV), unspecified);
        return (StepPart21.Parse(writer.WriteFile("large-net.stp", "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF")), id);

        ulong AddPoint(int x, int y) =>
            writer.AddDistinct("CARTESIAN_POINT", new Text(""), new List([new Real(x), new Real(y), new Real(0)]));
    }

    private static List Multiplicities(int count) =>
        new([.. Enumerable.Range(0, count).Select(i => (StepParameter)new Integer(i == 0 || i == count - 1 ? 2 : 1))]);

    private static List Knots(int count) =>
        new([.. Enumerable.Range(0, count).Select(i => (StepParameter)new Real(i / (double)(count - 1)))]);
}
