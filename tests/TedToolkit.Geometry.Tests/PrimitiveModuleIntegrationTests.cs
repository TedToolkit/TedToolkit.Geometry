// SPDX-FileCopyrightText: Copyright (c) 2026 the solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Cross-module regressions for the public constructor families declared in primitive.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PrimitiveModuleIntegrationTests
{
    [Test]
    public async Task Should_order_constructed_curves_and_build_the_same_closed_boundaries()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var inputs = JsonDocument.Parse(File.ReadAllText(Path.Combine(directory, "solidcore-primitive-curve-ops-cases.json")));
        var records = new Dictionary<string, int[]>(StringComparer.Ordinal);
        foreach (var line in File.ReadLines(Path.Combine(directory, "solidcore-primitive-curve-ops-goldens.jsonl")))
        {
            using var record = JsonDocument.Parse(line);
            if (!record.RootElement.TryGetProperty("case", out var key) ||
                !key.GetString()!.StartsWith("order_", StringComparison.Ordinal))
                continue;
            var values = record.RootElement.GetProperty("values").GetProperty("rec").EnumerateArray();
            records.Add(key.GetString()!, values.Select(cell => checked((int)cell.GetDouble())).ToArray());
        }

        var seen = new HashSet<string>(StringComparer.Ordinal);
        foreach (var item in inputs.RootElement.GetProperty("cases").EnumerateArray())
        {
            var input = item.GetProperty("inputs");
            if (input.GetProperty("op").GetString() != "order")
                continue;
            var key = item.GetProperty("name").GetString()!;
            await Assert.That(seen.Add(key)).IsTrue();
            var expected = records[key];
            var curves = input.GetProperty("curves").EnumerateArray().SelectMany(ReadCurves).ToArray();
            var portable = Array.ConvertAll(curves, CurveConverter.ToRecord);
            var success = CurveOperations.TryOrderLoops(portable, out var order);
            await Assert.That(success).IsEqualTo(expected[0] == 0);
            if (!success)
            {
                await Assert.That(expected.SequenceEqual([1007])).IsTrue();
                await Assert.That(() => BrepPrimitives.CreatePlanarFaces(curves)).Throws<ArgumentException>();
                continue;
            }

            var uses = order!.Curves.ToArray();
            await Assert.That(uses.Length).IsEqualTo(expected[1]);
            await Assert.That(uses.Select(use => use.CurveIndex).SequenceEqual(expected.Skip(2))).IsTrue();
            var body = BrepPrimitives.CreatePlanarFaces(curves);
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(body.Faces.Length).IsEqualTo(order.CurveCounts.Length);
            var area = key switch
            {
                "order_rectangle" => 60d,
                "order_shuffled_square" => 100d,
                "order_two_circles" => 34 * Math.PI,
                _ => throw new InvalidDataException(key),
            };
            await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(2e-5);
        }
        await Assert.That(seen.Count).IsEqualTo(5);
        await Assert.That(seen.SetEquals(records.Keys)).IsTrue();
    }

    [Test]
    [Arguments("offset-inset", CurveOffsetSide.Left, false, false)]
    [Arguments("offset-outer", CurveOffsetSide.Right, false, false)]
    [Arguments("offset-both", CurveOffsetSide.Both, false, false)]
    [Arguments("offset-round-shell", CurveOffsetSide.Right, true, true)]
    public async Task Should_offset_the_actual_boundaries_lifted_from_a_corner_surface(
        string scenario, CurveOffsetSide side, bool round, bool shell)
    {
        var surface = BSplineSurface.CreateBilinear(new(0, 0, 0), new(8, 0, 0), new(0, 6, 0), new(8, 6, 0));
        await Assert.That(PlanarGeometry.TryCreateRectangle(new(.5, .5, 0), 1, 1, out var uv)).IsTrue();
        var lifted = uv.Select(edge => surface.LiftCurve(edge.ToBSplineCurve(), 1e-8).Curve).ToArray();
        int[] permutation = [1, 3, 0, 2];
        var shuffled = permutation.Select(index => (ICurve3d)lifted[index]).ToArray();
        var (sheet, sources) = BrepPrimitives.CreatePlanarFacesWithEdges(shuffled);
        await Assert.That(sheet.GetSurfaceArea()).IsEqualTo(48d).Within(1e-8);
        await Assert.That(sources.Select(source => source.CurveIndex).Order().SequenceEqual([0, 1, 2, 3])).IsTrue();

        var recovered = new ICurve3d[4];
        foreach (var (id, inputIndex) in sources)
        {
            var index = permutation[inputIndex];
            var edge = sheet.GetEdge(id);
            var spline = (BSplineCurve)edge.Curve;
            var start = new Point3d(8 * uv[index].Start.X, 6 * uv[index].Start.Y, 0);
            var end = new Point3d(8 * uv[index].End.X, 6 * uv[index].End.Y, 0);
            if (spline.Evaluate(spline.DomainStart).OffsetFrom(start).Length > 1e-9)
                spline = spline.Reverse();
            await Assert.That(spline.Evaluate(spline.DomainStart).OffsetFrom(start).Length).IsLessThan(1e-9);
            await Assert.That(spline.Evaluate(spline.DomainEnd).OffsetFrom(end).Length).IsLessThan(1e-9);
            recovered[index] = spline;
        }

        var result = BrepPrimitives.CreateOffsetProfile(recovered, 1, side, round, shell);
        var reference = await SolidCoreReference.ReadObservations("swung_and_offset_profiles", "TEDTOOLKIT_SWUNG_AND_OFFSET_PROFILES_REFERENCE");
        var expected = reference[scenario];
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Loops.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expected[2]).Within(2e-5);
    }

    private static ICurve3d[] ReadCurves(JsonElement curve)
    {
        switch (curve.GetProperty("kind").GetString())
        {
            case "segment":
                return [new LineSegment3d(ReadPoint(curve.GetProperty("start")), ReadPoint(curve.GetProperty("end")))];
            case "circle":
                if (BSplineCurve.TryCreateCircle(ReadPoint(curve.GetProperty("center")), curve.GetProperty("radius").GetDouble(), out var circle))
                    return [circle];
                break;
            case "rectangle":
                if (PlanarGeometry.TryCreateRectangle(ReadPoint(curve.GetProperty("center")), curve.GetProperty("length").GetDouble(),
                        curve.GetProperty("width").GetDouble(), out var rectangle))
                    return Array.ConvertAll(rectangle, edge => (ICurve3d)edge);
                break;
        }
        throw new InvalidDataException(curve.ToString());
    }

    private static Point3d ReadPoint(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble(), point[2].GetDouble());
}
