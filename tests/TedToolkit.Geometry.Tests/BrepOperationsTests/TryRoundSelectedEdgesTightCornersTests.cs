// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the convex branch in solidcore/tests/issue_2403_chain_over_end_curve.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesTightCornersTests
{
    /// <summary>Checks the exact bridge net and the circular shoulder of the first convex corner.</summary>
    [Test]
    public async Task Should_build_the_native_rational_quadratic_corner()
    {
        var patch = BrepPrimitives.CreateTightBoxCornerPatch(new(0, 0, 20), new(0, 1, 0), new(1, 0, 0), 2, 5);
        var expectedWeights = new[] { 1d, Math.Sqrt(.5), 1d, Math.Sqrt(.5), Math.Sqrt(.5) * Math.Sqrt(.5), Math.Sqrt(.5), 1d, Math.Sqrt(.5), 1d };
        await Assert.That((patch.DegreeU, patch.DegreeV, patch.ControlPointCountU, patch.ControlPointCountV)).IsEqualTo((2, 2, 3, 3));
        await Assert.That(patch.Weights.SequenceEqual(expectedWeights)).IsTrue();
        await Assert.That(patch.Evaluate(0, 0)).IsEqualTo(new Point3d(0, 2, 15));
        await Assert.That(patch.Evaluate(1, 0)).IsEqualTo(new Point3d(2, 0, 15));
        await Assert.That(patch.Evaluate(.5, 1).OffsetFrom(new(5, 5, 20)).Length).IsLessThan(1e-13);
        var (shoulder, _, tangent) = patch.EvaluateWithDerivatives(.5, 0);
        await Assert.That(double.Hypot(shoulder.X - 2, shoulder.Y - 2)).IsEqualTo(2).Within(1e-13);
        await Assert.That(double.Hypot(tangent.X, tangent.Y)).IsLessThan(1e-12);
        await Assert.That(tangent.Z).IsGreaterThan(0);
    }

    /// <summary>Rounds all eight top edges with four shared tight patches and the native removed volume.</summary>
    [Test]
    [Arguments(2.5)]
    [Arguments(5d)]
    [Arguments(8d)]
    public async Task Should_round_the_complete_rim_over_four_tighter_convex_corners(double radius)
    {
        var (source, stock, rim) = RoundedVerticalStock();
        var original = JsonSerializer.Serialize(source);
        var selection = rim.Select(id => new BrepEdgeRound(id, radius)).ToArray();
        if (!BrepOperations.TryRoundSelectedEdges(source, selection, out var rounded, out var made))
            throw new InvalidOperationException("The complete tight-corner rim was refused.");
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(rounded, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((18, 36, 20));
        await Assert.That(made.Length).IsEqualTo(8);
        await Assert.That(made.Count(id => rounded.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord cylinder && cylinder.Radius == radius))
            .IsEqualTo(4);
        var retained = rounded.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Where(cylinder => cylinder.Radius == 2);
        await Assert.That(source.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().ToHashSet().SetEquals(retained))
            .IsTrue();
        var patches = made.Where(id => rounded.Faces[id.Index].Surface is { DegreeU: 2, DegreeV: 2, Weights.Length: 9 }).ToHashSet();
        await Assert.That(patches.Count).IsEqualTo(4);

        var strip = (120 - 8 * radius) * (1 - Math.PI / 4) * radius * radius;
        var corners = 4 * (radius / 3) * (radius * radius - 4 * (1 - Math.PI / 4));
        var removed = stock.GetVolume(1e-10) - body.GetVolume(1e-10);
        await Assert.That(removed).IsEqualTo(strip + corners).Within(1e-9 * (strip + corners));
        var matching = await CheckNamedSeams(body, patches, radius);
        await Assert.That(matching).IsEqualTo(12);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Refuses a single curved corner and a complete loop whose radius removes the top support.</summary>
    [Test]
    public async Task Should_refuse_an_isolated_arc_or_a_radius_past_the_available_room()
    {
        var (source, stock, rim) = RoundedVerticalStock();
        var bytes = JsonSerializer.Serialize(source);
        var arc = rim.First(id => !IsAffine(stock.GetEdge(id)));
        var oversized = rim.Select(id => new BrepEdgeRound(id, 11)).ToArray();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, [new(arc, 5)], out var partial, out var partialFaces)).IsFalse();
        await Assert.That(partial).IsNull();
        await Assert.That(partialFaces.IsEmpty).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, oversized, out var output, out var made)).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(bytes);
    }

    /// <summary>Refuses a retained source edge whose authored local zone or curve label needs to be carried through the rebuild.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_an_explicit_retained_edge_property(bool localZone)
    {
        var (source, stock, rim) = RoundedVerticalStock();
        var index = Enumerable.Range(0, stock.Edges.Length).First(i =>
        {
            var edge = stock.GetEdge(new(i));
            return At(edge, 0).Z == 0 && At(edge, 1).Z == 0 && IsAffine(edge);
        });
        var retained = source.Edges[index];
        var spatial = stock.GetEdge(new(index));
        var a = At(spatial, 0);
        var b = At(spatial, 1);
        var edited = localZone ? retained with { Tolerance = 1e-4 } : retained with
        {
            CurveLabel = new SegmentRecord(new(a.X, a.Y, a.Z), new(b.X, b.Y, b.Z)),
        };
        var annotated = source with { Edges = source.Edges.SetItem(index, edited) };
        annotated.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(annotated, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var requested = rim.Select(id => new BrepEdgeRound(id, 5)).ToArray();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(annotated, requested, out var output, out var made)).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
    }

    /// <summary>Separates the round's tight geometric proof from general validity of a toleranced bottom edge.</summary>
    [Test]
    public async Task Should_refuse_an_affine_carrier_displaced_from_its_rounded_box_vertices()
    {
        var (source, stock, rim) = RoundedVerticalStock();
        var index = Enumerable.Range(0, stock.Edges.Length).First(i =>
        {
            var edge = stock.GetEdge(new(i));
            return At(edge, 0).Z == 0 && At(edge, 1).Z == 0 && IsAffine(edge);
        });
        var retained = source.Edges[index];
        var spline = (SplineCurveRecord)retained.Curve;
        const double shift = 1e-7;
        var displaced = spline with { Controls = [.. spline.Controls.Select(point => point with { Z = point.Z + shift })] };
        // Full endpoint checks use the edge and vertex zones. Give the displacement an explicit edge zone.
        var edited = source with { Edges = source.Edges.SetItem(index, retained with { Curve = displaced, Tolerance = 1e-6 }) };
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var qualified = BrepConverter.ToKernel(edited, validateTopology: true);
        var full = qualified.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));

        var origin = stock.Vertices[0].Point;
        var extent = stock.Vertices.ToArray().Max(vertex =>
            Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(origin).MaximumMagnitude));
        var resolution = CertifiedGeometry.Gamma(512) * extent;
        var edgeId = new BrepEdgeId(index);
        var geometry = qualified.CheckEdgeGeometry(edgeId);
        await Assert.That(geometry.StartGap.GetValueOrDefault()).IsEqualTo(shift).Within(1e-14);
        await Assert.That(geometry.EndGap.GetValueOrDefault()).IsGreaterThan(resolution);
        await Assert.That(stock.TryBoundEdgeTrimGap(edgeId, 8 * resolution, out _)).IsTrue();
        await Assert.That(qualified.TryBoundEdgeTrimGap(edgeId, 8 * resolution, out _)).IsFalse();

        var requested = rim.Select(id => new BrepEdgeRound(id, 5)).ToArray();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(edited, requested, out var output, out var made)).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
    }

    private static (BrepRecord Source, Brep Body, BrepEdgeId[] Rim) RoundedVerticalStock()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 20, 20);
        var verticals = Enumerable.Range(0, box.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
            Math.Abs(At(box.GetEdge(id), 0).Z - At(box.GetEdge(id), 1).Z) > 19).Select(id => new BrepEdgeRound(id, 2)).ToArray();
        if (verticals.Length != 4 || !BrepOperations.TryRoundSelectedBoxEdges(BrepConverter.ToRecordWithRadialUses(box),
                verticals, out var source, out _))
            throw new InvalidOperationException("The rounded vertical box prerequisite was refused.");
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var rim = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
            new[] { 0d, .5, 1d }.All(t => Math.Abs(At(body.GetEdge(id), t).Z - 20) < 1e-8)).ToArray();
        if (rim.Length != 8)
            throw new InvalidOperationException("The top rim requires eight edges.");
        return (source, body, rim);
    }

    private static async Task<int> CheckNamedSeams(Brep body, HashSet<BrepFaceId> patches, double radius)
    {
        var material = body.Regions.ToArray().Single(region => !region.IsExterior && !region.IsVoid);
        var faceUses = body.GetShell(material.Shells[0]).Faces.ToArray().ToDictionary(side => side.Face);
        var z = 20 - radius;
        (Point3d A, Point3d B, Point3d Apex)[] corners =
        [
            (new(0, 2, z), new(2, 0, z), new(radius, radius, 20)),
            (new(38, 0, z), new(40, 2, z), new(40 - radius, radius, 20)),
            (new(40, 18, z), new(38, 20, z), new(40 - radius, 20 - radius, 20)),
            (new(2, 20, z), new(0, 18, z), new(radius, 20 - radius, 20)),
        ];
        var matching = 0;
        foreach (var (a, b, apex) in corners)
        {
            foreach (var (start, end) in new[] { (a, b), (a, apex), (b, apex) })
            {
                var id = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
                    .Single(edge => HasEnds(body.GetEdge(edge), start, end));
                var edge = body.GetEdge(id);
                var radial = body.GetRadialEdgeUses(id).ToArray();
                await Assert.That(radial.Length).IsEqualTo(2);
                await Assert.That(radial.Count(use => patches.Contains(use.Face))).IsEqualTo(1);
                await Assert.That(edge.Tolerance <= 8e-5).IsTrue();
                foreach (var t in new[] { .25, .5, .75 })
                {
                    var parameter = edge.Interval.Evaluate(t);
                    if (!body.TryGetEdgeUseFaceFrame(radial[0], parameter, faceUses[radial[0].Face], out var first) ||
                        !body.TryGetEdgeUseFaceFrame(radial[1], parameter, faceUses[radial[1].Face], out var second))
                        throw new InvalidOperationException("A tight-corner seam has no regular face frame at an interior station.");
                    await Assert.That(first.Normal.Direction.Dot(second.Normal.Direction)).IsEqualTo(1).Within(1e-9);
                    var p = edge.Curve.Evaluate(parameter);
                    var q = ReadTightCornerLift(body, radial[0], parameter);
                    var r = ReadTightCornerLift(body, radial[1], parameter);
                    await Assert.That(q.OffsetFrom(p).Length).IsLessThan(1e-6);
                    await Assert.That(r.OffsetFrom(p).Length).IsLessThan(1e-6);
                }
                matching++;
            }
        }
        return matching;

        static bool HasEnds(BrepEdge edge, Point3d a, Point3d b)
        {
            var start = At(edge, 0);
            var end = At(edge, 1);
            return start.OffsetFrom(a).Length < 1e-9 && end.OffsetFrom(b).Length < 1e-9 ||
                start.OffsetFrom(b).Length < 1e-9 && end.OffsetFrom(a).Length < 1e-9;
        }
    }

    private static bool IsAffine(BrepEdge edge) => At(edge, .5).OffsetFrom(At(edge, 0).Midpoint(At(edge, 1))).Length < 1e-8;

    private static Point3d ReadTightCornerLift(Brep body, BrepEdgeUseReference use, double parameter)
    {
        var face = body.GetFace(use.Face);
        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        var uv = trim.ParameterCurve.Evaluate(parameter);
        return face.Surface.Evaluate(uv.X, uv.Y);
    }

    private static Point3d At(BrepEdge edge, double fraction) => edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
}
