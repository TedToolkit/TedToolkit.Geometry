// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Recreates the sweeps supplied by #19724 before either edge round in solidcore-ops/tests/blend.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortRibFrustumUnionTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_the_original_short_rotated_rib_with_two_distinct_conical_roots(bool swap)
    {
        var cone = MakeFrustum();
        var rib = MakeRib();
        var stock = BrepConverter.ToRecordWithRadialUses(cone);
        var sector = BrepConverter.ToRecordWithRadialUses(rib);
        var oldStock = JsonSerializer.Serialize(stock);
        var oldSector = JsonSerializer.Serialize(sector);
        var (left, right) = swap ? (sector, stock) : (stock, sector);
        var raw = BrepOperations.Boolean(left, right, BrepBooleanOperation.Union)
            ?? throw new InvalidOperationException("The ordinary union must join the original 12-degree rib.");
        var result = ReadStrict(raw);
        var kernel = Brep.Boolean(ReadStrict(left), ReadStrict(right), BrepBooleanOperation.Union);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(JsonSerializer.Serialize(raw));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length)).IsEqualTo((7, 12, 8, 8));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(ClippedRibVolume()).Within(2e-5);
        await Assert.That(result.GetFace(new(1)).Loops.Length).IsEqualTo(2);
        await Assert.That(JsonSerializer.Serialize(raw.Faces[1].Surface)).IsEqualTo(JsonSerializer.Serialize(stock.Faces[1].Surface));
        await Assert.That(JsonSerializer.Serialize(raw.Loops[1])).IsEqualTo(JsonSerializer.Serialize(stock.Loops[1]));
        foreach (var (input, output) in new[] { (0, 3), (1, 4), (2, 5), (4, 6) })
            await Assert.That(JsonSerializer.Serialize(raw.Faces[output].Surface)).IsEqualTo(JsonSerializer.Serialize(sector.Faces[input].Surface));
        var low = result.GetEdge(new(3)).Interval.Min;
        var high = result.GetEdge(new(4)).Interval.Max;
        await Assert.That(low is > 3e-12 and < 4e-12).IsTrue();
        await Assert.That(high is > .99999990 and < .99999992).IsTrue();
        await Assert.That(result.GetEdge(new(6)).Interval.Min).IsEqualTo(low);
        await Assert.That(result.GetEdge(new(7)).Interval.Max).IsEqualTo(high);
        foreach (var i in new[] { 3, 4, 6, 7, 10 })
            await Assert.That(JsonSerializer.Serialize(raw.Edges[i].Curve)).IsEqualTo(JsonSerializer.Serialize(sector.Edges[i - 3].Curve));
        var hole = result.GetLoop(result.GetFace(new(1)).Loops[1]);
        await Assert.That(hole.TrimCount).IsEqualTo(4);
        for (var i = 0; i < hole.TrimCount; i++)
        {
            var trim = hole.GetTrim(i);
            await Assert.That(result.GetRadialEdgeUses(trim.Edge!.Value).Length).IsEqualTo(2);
        }
        await CheckMaterial(result, new(26.6, 32, 0), true);
        await CheckMaterial(result, new(26.6, 32, 5), false);
        await CheckMaterial(result, new(10, 10, 0), true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(cone))).IsEqualTo(oldStock);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rib))).IsEqualTo(oldSector);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_decline_a_sector_outside_the_wall_or_crossing_the_far_frustum_cap(bool beyondCap)
    {
        var cone = MakeFrustum();
        var rib = beyondCap ? MakeRib(beyondCap: true) : MakeRib(2);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rib));
        await Assert.That(Brep.TryUnionShortRibFrustum(cone, rib, 1e-8, default)).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rib))).IsEqualTo(before);
    }

    private static double ClippedRibVolume()
    {
        const double theta = 12 * Math.PI / 180;
        const double xa = 18.000000000030173, xb = 26.743129, xc = 27.370856941264005;
        var ra = 24 + xa / 4;
        var rb = double.Hypot(33.170913336, -3.486403479);
        var rc = 24 + xc / 4;
        var triangle = Math.Abs((xb - xa) * (rc - ra) - (rb - ra) * (xc - xa)) / 2;
        return Math.PI * 48 / 3 * (24 * 24 + 24 * 36 + 36 * 36) + theta * triangle * (ra + rb + rc) / 3;
    }

    [Test]
    public async Task Should_withhold_the_quarter_span_bound_on_a_reclocked_closed_frustum()
    {
        // Move the second and third angular breaks on both end rings, both cap
        // pcurves and the wall. This preserves the solid and its angular locus.
        var record = BrepConverter.ToRecordWithRadialUses(MakeFrustum());
        ImmutableArray<double> knots = [0, 0, 0, .25, .25, .56, .56, .81, .81, 1, 1, 1];
        var edges = record.Edges;
        var loops = record.Loops;
        foreach (var (edge, cap) in new[] { (1, 0), (2, 2) })
        {
            var ring = (SplineCurveRecord)edges[edge].Curve;
            edges = edges.SetItem(edge, edges[edge] with { Curve = ring with { Knots = knots } });
            var loop = loops[cap];
            var trim = loop.Trims[0];
            var uv = (SplineCurveRecord)trim.ParameterCurve;
            loops = loops.SetItem(cap, loop with { Trims = loop.Trims.SetItem(0, trim with { ParameterCurve = uv with { Knots = knots } }) });
        }
        var wall = record.Faces[1];
        if (wall.Surface is not SplineSurfaceRecord form)
            throw new InvalidOperationException("The original frustum wall must carry its rational rotational spline.");
        var stock = ReadStrict(record with { Edges = edges, Loops = loops,
            Faces = record.Faces.SetItem(1, wall with { Surface = form with { KnotsU = knots } }) });
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(Brep.TryUnionShortRibFrustum(stock, MakeRib(), 1e-8, default)).IsNull();
    }

    private static async Task CheckMaterial(Brep result, Point3d at, bool occupied)
    {
        var location = result.ClassifyPoint(at);
        await Assert.That(location.Region is { } id && result.GetRegion(id).IsVoid == !occupied).IsTrue();
    }

    internal static Brep MakeFrustum() => Sweep([default, new(0, 0, -24), new(48, 0, -36), new(48, 0, 0)], 360);

    internal static Brep MakeRib(double outward = 0, bool beyondCap = false) => Sweep([new(18, 28.343874018 + outward, -2.979061203),
        new(beyondCap ? 55 : 26.743129, (beyondCap ? 45 : 33.170913336) + outward, -3.486403479),
        new(27.370857, 30.673754386 + outward, -3.223941497)], 12);

    private static Brep Sweep(Point3d[] profile, double degrees)
    {
        var edges = Enumerable.Range(0, profile.Length)
            .Select(i => new LineSegment3d(profile[i], profile[(i + 1) % profile.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateRotationalSweep(edges, default, new(1, 0, 0), degrees, capEnds: true);
    }

    internal static Brep ReadStrict(BrepRecord record)
    {
        var json = JsonSerializer.Serialize(record);
        var restored = JsonSerializer.Deserialize<BrepRecord>(json) ?? throw new InvalidOperationException("The native record must read back.");
        BrepConverter.ValidateRecord(restored);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(restored, validateTopology: true);
    }
}
