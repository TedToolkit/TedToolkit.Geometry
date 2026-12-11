// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays a_ledge_twin_of_four_edges_rolls_over_in_one_call in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PlanarLedgeRolloverAssemblyTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_assemble_the_lower_cliff_rollover_on_the_held_stair_charts(bool reverse)
    {
        var stock = ReadStock();
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(source);
        var convex = new BrepEdgeRound(Pick(stock, new(0, -5, 0)), 1);
        var concave = new BrepEdgeRound(Pick(stock, new(5, 0, 0)), .4);
        var seam = Pick(stock, new(0, 5, 0));
        var (first, second) = reverse ? (concave, convex) : (convex, concave);

        var accepted = ExactRoundBuilder.TryAssemblePlanarLedgeRollover(stock, first, second, Tolerance, default,
            out var assembled, out var faces);
        await Assert.That(accepted).IsTrue();
        if (assembled is null)
            throw new InvalidOperationException("The two-radius stair lost its closed rollover assembly.");

        await Assert.That(faces.Select(id => id.Index).ToArray().SequenceEqual([9, 10, 11])).IsTrue();
        await Assert.That(assembled.GetEdge(seam)).IsEqualTo(stock.GetEdge(seam));
        foreach (var occurrence in stock.GetRadialEdgeUses(seam).ToArray())
        {
            var target = assembled.GetRadialEdgeUses(seam).ToArray().Single(use => use.Face == occurrence.Face);
            await Assert.That(Trim(assembled, target)).IsSameReferenceAs(Trim(stock, occurrence));
        }

        var bottom = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => stock.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z == -10));
        var bottomFace = stock.GetFace(bottom);
        await Assert.That(assembled.GetFace(bottom)).IsSameReferenceAs(bottomFace);
        var bottomLoop = bottomFace.Loops[0];
        await Assert.That(assembled.GetLoop(bottomLoop)).IsSameReferenceAs(stock.GetLoop(bottomLoop));
        await CheckClipped(assembled, new(5, -10, 0), new(1, -10, 0));
        await CheckClipped(assembled, new(0, -10, -5), new(0, -10, -1));
        await CheckClipped(assembled, new(10, -5, 0), new(10, -.4, 0));
        await CheckClipped(assembled, new(10, 0, 5), new(10, 0, .4));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);

        var record = BrepConverter.ToRecordWithRadialUses(assembled);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var validation = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((12, 29, 19));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(2998.2077578655476).Within(2e-6);

        var roll = faces[1];
        var label = result.GetFace(roll).SurfaceLabel as TorusFaceLabel ??
            throw new InvalidOperationException("The new transition must be a ring torus.");
        await Assert.That(label.MajorRadius).IsEqualTo(1.4);
        await Assert.That(label.MinorRadius).IsEqualTo(.4);
        await Assert.That(label.Frame.Origin).IsEqualTo(new Point3d(1, -.4, -1));
        await Assert.That(Math.Abs(label.Frame.ZAxis.Y)).IsEqualTo(1d);
        var boundary = result.GetFaceEdgeIds(roll);
        await Assert.That(boundary.Length).IsEqualTo(4);
        const double major = 1.4;
        var exit = new Point3d(0, 0, Math.Sqrt(major * major - 1) - 1);
        var q = new Point3d(0, -.4, -1);
        var p = new Point3d(1, -.4, 0);
        var u = new Point3d(1, 0, .4);
        await CheckEdge(q, exit, cylinder: false);
        await CheckEdge(u, exit, cylinder: false);
        await CheckEdge(p, q, cylinder: true);
        await CheckEdge(p, u, cylinder: true);
        await CheckCap(faces[0], new(1, -10, 0), new(0, -10, -1), 1);
        await CheckCap(faces[2], new(10, -.4, 0), new(10, 0, .4), .4);

        var split = Enumerable.Range(0, result.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(vertex => Near(result.GetVertex(vertex).Point, exit));
        await Assert.That(result.Edges.ToArray().Count(edge => edge.StartVertex == split || edge.EndVertex == split)).IsEqualTo(3);

        async Task CheckEdge(Point3d a, Point3d b, bool cylinder)
        {
            var id = FindBoundaryEdge(result, roll, a, b);
            var neighbor = result.GetRadialEdgeUses(id).ToArray().Single(use => use.Face != roll).Face;
            await Assert.That(result.GetFace(neighbor).SurfaceLabel is CylinderFaceLabel).IsEqualTo(cylinder);
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }

        async Task CheckCap(BrepFaceId cylinderFace, Point3d a, Point3d b, double radius)
        {
            var id = FindBoundaryEdge(result, cylinderFace, a, b);
            var neighbor = result.GetRadialEdgeUses(id).ToArray().Single(use => use.Face != cylinderFace).Face;
            await Assert.That(result.GetFace(neighbor).Plane).IsNotNull();
            var cylinder = (CylinderFaceLabel)result.GetFace(cylinderFace).SurfaceLabel!;
            var edge = result.GetEdge(id);
            var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var offset = middle.OffsetFrom(cylinder.Frame.Origin);
            await Assert.That(offset.Cross(cylinder.Frame.ZAxis).Length).IsEqualTo(radius).Within(1e-8);
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }

        async Task CheckClipped(Brep made, Point3d pick, Point3d moved)
        {
            var id = Pick(stock, pick);
            var original = stock.GetEdge(id);
            var held = made.GetEdge(id);
            var atStart = !held.Interval.Min.Equals(original.Interval.Min);
            var newPoint = made.GetVertex((atStart ? held.StartVertex : held.EndVertex)!.Value).Point;
            var contact = stock.ClosestPointOnEdge(id, newPoint, 0)?.EdgeParameter ??
                throw new InvalidOperationException("The new corner must lie on the old edge clock.");
            await Assert.That(Near(newPoint, moved)).IsTrue();
            await Assert.That(held.Curve).IsSameReferenceAs(original.Curve);
            await Assert.That(held.Tolerance).IsEqualTo(original.Tolerance);
            var expected = atStart ? new ParameterInterval(contact, original.Interval.Max) : new(original.Interval.Min, contact);
            await Assert.That(held.Interval).IsEqualTo(expected);
            foreach (var use in stock.GetRadialEdgeUses(id).ToArray())
            {
                var old = Trim(stock, use);
                var newUse = made.GetRadialEdgeUses(id).ToArray().Single(candidate => candidate.Face == use.Face);
                var bounded = Trim(made, newUse) as BoundedUvCurve ??
                    throw new InvalidOperationException("The clipped pcurve must retain its original basis.");
                await Assert.That(bounded.Source).IsSameReferenceAs(old is BoundedUvCurve prior ? prior.Source : old);
                await Assert.That((bounded.DomainStart, bounded.DomainEnd)).IsEqualTo((expected.Min, expected.Max));
            }
        }
    }

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-8;

    private static BrepEdgeId FindBoundaryEdge(Brep body, BrepFaceId face, Point3d a, Point3d b) =>
        body.GetFaceEdgeIds(face).Single(id =>
        {
            var edge = body.GetEdge(id);
            var from = body.GetVertex(edge.StartVertex!.Value).Point;
            var to = body.GetVertex(edge.EndVertex!.Value).Point;
            return Near(from, a) && Near(to, b) || Near(from, b) && Near(to, a);
        });

    private static ICurve3d Trim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;

    private static Brep ReadStock()
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var stock = Brep.Boolean(Box(new(0, -10, -10), 10, 20, 10), Box(default, 10, 10, 10),
            BrepBooleanOperation.Union).Imprint(Box(new(-5, 0, 0), 5, 10, 10));
        return BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(stock), validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
