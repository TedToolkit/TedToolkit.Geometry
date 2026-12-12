// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class MixedCornerTangentSideRolloverTests
{
    private const string Fixture = "mixed_corner_tangent_side_rollover";
    private const string Override = "TEDTOOLKIT_MIXED_CORNER_TANGENT_SIDE_ROLLOVER_REFERENCE";
    private const double PickTolerance = 1e-7;

    [Test]
    [Arguments("0.5", "0.5", false)]
    [Arguments("0.5", "0.5", true)]
    [Arguments("1", "1", false)]
    [Arguments("1", "1", true)]
    [Arguments("2", "2", false)]
    [Arguments("2", "2", true)]
    [Arguments("4", "4", false)]
    [Arguments("4", "4", true)]
    [Arguments("0.5", "1", false)]
    [Arguments("0.5", "1", true)]
    [Arguments("1", "0.5", false)]
    [Arguments("1", "0.5", true)]
    [Arguments("1", "2", false)]
    [Arguments("1", "2", true)]
    [Arguments("2", "1", false)]
    [Arguments("2", "1", true)]
    [Arguments("1", "4", false)]
    [Arguments("1", "4", true)]
    [Arguments("4", "1", false)]
    [Arguments("4", "1", true)]
    public async Task Should_recover_the_native_mixed_cusp_on_the_selected_round_entry(string convexRadius, string concaveRadius,
        bool reverse)
    {
        // SolidCore d8b62e4e, using SolidCraft's configured fixes and the public filled-mitre blend.
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "source");
        var input = BrepConverter.FromSolidCoreRecord(source);
        var preserved = JsonSerializer.Serialize(input);
        var body = BrepConverter.ToKernel(input, validateTopology: true);
        var cuspPoint = new Point3d(40, -10, 15);
        var cusp = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i)).Single(id =>
            body.GetVertex(id).Point.OffsetFrom(cuspPoint).Length < PickTolerance);
        var convex = PickIncidentEdge(body, cusp, new(20, -10, 15));
        var concave = PickIncidentEdge(body, cusp, new(30, 0, 15));
        var order = reverse ? "concave-first" : "convex-first";
        var expected = observations[convexRadius == concaveRadius ?
            $"radius-{convexRadius}-{order}" : $"radii-{convexRadius}-{concaveRadius}-{order}"];
        var first = new BrepEdgeRound(convex, expected[0]);
        var second = new BrepEdgeRound(concave, expected.Length == 6 ? expected[0] : expected[6]);
        if (reverse)
            (first, second) = (second, first);

        var accepted = BrepOperations.TryRoundSelectedEdges(input, [first, second], out var rounded, out var roundFaces);

        await Assert.That(accepted).IsTrue();
        await Assert.That(rounded is not null).IsTrue();
        rounded!.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(roundFaces.Distinct().Count()).IsEqualTo((int)expected[5]);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo(((int)expected[2], (int)expected[3], (int)expected[4]));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(expected[1]).Within(5e-5);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(preserved);
        var zones = ReadTransitionRailZones(result);
        var expectedZones = observations[$"rail-zones-{convexRadius}-{concaveRadius}"];
        await Assert.That(zones.Length).IsEqualTo(2);
        await Assert.That(zones[0]).IsEqualTo(expectedZones[0]).Within(1e-10).Because("the inserted boss rail");
        // SolidCore bounds the owner trim at one thousandth of the 4e-5
        // approximation tolerance and doubles that distance when it raises the zone.
        await Assert.That(zones[1]).IsEqualTo(expectedZones[1]).Within(8e-8).Because("the earlier-round trim");

        if (convexRadius == "0.5" && concaveRadius == "0.5")
        {
            var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "half-solid");
            var nativeBody = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(native), validateTopology: true);
            var prior = ReadConvexRound(result);
            var expectedPrior = ReadConvexRound(nativeBody);
            await Assert.That(result.GetFace(prior).Surface.ActiveSurfaceBounds)
                .IsEqualTo(nativeBody.GetFace(expectedPrior).Surface.ActiveSurfaceBounds);
            var intervals = ReadAxialRailIntervals(result, prior);
            var nativeIntervals = ReadAxialRailIntervals(nativeBody, expectedPrior);
            await Assert.That(intervals.Length).IsEqualTo(nativeIntervals.Length);
            for (var i = 0; i < intervals.Length; i++)
            {
                await Assert.That(intervals[i].Min).IsEqualTo(nativeIntervals[i].Min).Within(1e-12);
                await Assert.That(intervals[i].Max).IsEqualTo(nativeIntervals[i].Max).Within(1e-12);
            }

            var actual = result.Vertices.ToArray();
            foreach (var vertex in native.GetProperty("vertices").EnumerateArray())
            {
                var point = vertex.GetProperty("point");
                var expectedPoint = new Point3d(point[0].GetDouble(), point[1].GetDouble(), point[2].GetDouble());
                await Assert.That(actual.Min(v => v.Point.OffsetFrom(expectedPoint).Length))
                    .IsLessThan(5e-5).Because($"native vertex {expectedPoint}");
            }
        }
    }

    private static BrepFaceId ReadConvexRound(Brep body) => Enumerable.Range(0, body.Faces.Length)
        .Select(i => new BrepFaceId(i)).Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: < 1 });

    private static double[] ReadTransitionRailZones(Brep body)
    {
        var transition = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            body.GetFace(id) is { SurfaceLabel: null, Surface: { ControlPointCountU: 3, DegreeV: 3 } });
        var owners = new List<(double Radius, double Zone)>();
        foreach (var id in body.GetFaceEdgeIds(transition))
            foreach (var use in body.GetRadialEdgeUses(id))
                if (use.Face != transition && body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel cone)
                    owners.Add((cone.Radius, body.GetEdge(id).Tolerance));
        return owners.OrderByDescending(owner => owner.Radius).Select(owner => owner.Zone).ToArray();
    }

    private static ParameterInterval[] ReadAxialRailIntervals(Brep body, BrepFaceId round)
    {
        var cylinder = (CylinderFaceLabel)body.GetFace(round).SurfaceLabel!;
        return body.GetFaceEdgeIds(round).ToArray().Select(body.GetEdge).Where(edge =>
        {
            var path = edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min));
            return path.Length > 1 && path.Cross(cylinder.Frame.ZAxis).Length < PickTolerance;
        }).Select(edge => edge.Interval).OrderBy(interval => interval.Max).ToArray();
    }

    private static BrepEdgeId PickIncidentEdge(Brep body, BrepVertexId vertex, Point3d point)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if ((edge.StartVertex == vertex || edge.EndVertex == vertex) &&
                edge.Curve.DropPoint(point, new(InitialParameter: edge.Interval.Midpoint), edge.Interval).Solution is
                    { Distance: < PickTolerance })
                return new(i);
        }

        throw new InvalidOperationException($"No incident edge passes through {point}.");
    }
}
