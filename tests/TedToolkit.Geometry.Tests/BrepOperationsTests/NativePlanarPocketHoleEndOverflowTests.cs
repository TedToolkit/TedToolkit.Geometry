// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays round_end_past_side_edge.rs::a_round_past_its_side_edge_end_beside_a_hole_is_cut_by_the_end_face.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativePlanarPocketHoleEndOverflowTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(1.5d)]
    [Arguments(3d)]
    [Arguments(4d)]
    public async Task Should_keep_the_round_on_the_original_pocket_plane_beside_the_hole(double radius)
    {
        var raw = MakePocketStock();
        var stock = ReadPocketStock(raw, out var stockRecord);
        var rim = FindEdge(raw, new(24, 0, 8), new(20, 0, 8));
        var arc = raw.GetEdge(rim);
        await Assert.That(raw.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(raw.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length)).IsEqualTo((11, 26, 17, 11));
        var full = stock.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(7_680 - 16 * Math.PI).Within(1e-6);
        await Assert.That(arc.Interval).IsEqualTo(new ParameterInterval(0, Math.Tau));
        await Assert.That(arc.Interval.HasSameBounds(arc.Curve.DomainStart, arc.Curve.DomainEnd)).IsTrue();
        await Assert.That(raw.CheckEdgeGeometry(rim).CoincidentControlSpan).IsNull();
        await Assert.That(raw.TryBoundEdgeTrimGap(rim, Tolerance, out _)).IsTrue();

        var tangent = FindEdge(stock, new(20, 0, 0), new(20, 0, 8));
        var tangentUse = stock.GetRadialEdgeUses(tangent).ToArray().Single(use => stock.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel);
        var bore = stock.GetFace(tangentUse.Face).SurfaceLabel as CylinderFaceLabel ?? throw new InvalidOperationException("The notch must retain its bore.");
        await Assert.That(bore.Radius).IsEqualTo(2d);
        await Assert.That((bore.Frame.Origin.X, bore.Frame.Origin.Y)).IsEqualTo((22d, 0d));
        await Assert.That(Math.Abs(bore.Frame.ZAxis.Z)).IsEqualTo(1d);
        await Assert.That(stock.TryBoundEdgeTrimGap(tangent, Tolerance, out _)).IsTrue();
        await Assert.That(stock.TryBoundEdgeTrimGap(rim, Tolerance, out _)).IsTrue();

        var guide = FindEdge(stock, new(0, 0, 10), new(20, 0, 10));
        await Assert.That(stock.GetRadialEdgeUses(guide).ToArray().All(use => stock.GetFace(use.Face).Plane is not null)).IsTrue();
        var prepared = ExactRoundBuilder.TryPreparePocketHoleRoundEnd(stock, guide, radius, Tolerance, out var geometry);
        await Assert.That(prepared).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The two original end planes must supply exact ribs.");
        await Assert.That(geometry.BoreOwner).IsEqualTo(tangentUse.Face);
        await Assert.That(geometry.Tangent).IsEqualTo(tangent);
        await Assert.That(geometry.ShelfStation.HasValue).IsEqualTo(radius > 2);
        var terminal = new Point3d(20, 0, 10 - radius);
        await Near(geometry.NearRib.ControlPoints[0], terminal);
        await Near(geometry.NearRib.ControlPoints[^1], new(20, radius, 10));
        await CheckPreparedLift(geometry.FarOwner, geometry.FarRib, geometry.FarParameters, geometry.FarDomain);
        await CheckPreparedLift(geometry.NearOwner, geometry.NearRib, geometry.NearParameters, geometry.NearDomain);

        var before = JsonSerializer.Serialize(stockRecord);
        var accepted = ExactRoundBuilder.TryInsertOpenRound(stock, guide, radius, out var rounded, out var made, Tolerance);
        await Assert.That(accepted).IsTrue();
        if (rounded is null)
            throw new InvalidOperationException("The near rib must be cut at the wall even where the front rail meets the bore.");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rounded))) ??
            throw new InvalidOperationException("The completed round and retained bore must admit strict exchange.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo(radius > 2 ? (13, 31, 20) : (12, 29, 19));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(7_680 - 16 * Math.PI - 20 * radius * radius * (1 - Math.PI / 4)).Within(2e-6);
        await Assert.That(result.GetFace(made).SurfaceLabel is CylinderFaceLabel label && label.Radius == radius).IsTrue();
        await Assert.That(rounded.GetEdge(rim)).IsEqualTo(stock.GetEdge(rim));
        var boundary = result.GetFaceEdgeIds(made);
        await Assert.That(boundary.Length).IsEqualTo(radius > 2 ? 5 : 4);
        foreach (var id in boundary)
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        if (radius < 2)
        {
            await Assert.That(rounded.GetEdge(tangent)).IsEqualTo(stock.GetEdge(tangent));
            var rib = FindEdge(result, terminal, new(20, radius, 10));
            await Assert.That(result.GetRadialEdgeUses(rib).ToArray().Any(use => use.Face == geometry.NearOwner)).IsTrue();
            return;
        }

        var original = stock.GetEdge(tangent);
        var retained = rounded.GetEdge(tangent);
        await Assert.That(retained.Curve).IsSameReferenceAs(original.Curve);
        var touch = stock.ClosestPointOnEdge(tangent, terminal, 0)?.EdgeParameter ??
            throw new InvalidOperationException("The split must retain the original rational tangent carrier.");
        var overlap = FindEdge(rounded, terminal, new(20, 0, 8));
        var remaining = rounded.GetEdge(overlap);
        await Assert.That(remaining.Curve).IsSameReferenceAs(original.Curve);
        await Assert.That(retained.Interval.Length + remaining.Interval.Length).IsEqualTo(original.Interval.Length).Within(1e-14);
        await Assert.That(retained.Interval.Contains(touch) && remaining.Interval.Contains(touch)).IsTrue();
        var extra = new BrepFaceId(stock.Faces.Length + 1);
        await Assert.That(rounded.GetFace(geometry.NearOwner)).IsSameReferenceAs(stock.GetFace(geometry.NearOwner));
        var transferredPlane = result.GetFace(extra).Plane ?? throw new InvalidOperationException("The added cap must retain the terminal plane.");
        var originalPlane = stock.GetFace(geometry.NearOwner).Plane ?? throw new InvalidOperationException("The terminal face must remain planar.");
        await Assert.That((transferredPlane.Origin, transferredPlane.AxisU, transferredPlane.AxisV))
            .IsEqualTo((originalPlane.Origin, originalPlane.AxisU, originalPlane.AxisV));
        var transferredUse = result.GetRadialEdgeUses(overlap).ToArray().Single(use => use.Face == extra);
        var transferredTrim = Trim(result, transferredUse).ParameterCurve;
        await Assert.That(remaining.Interval.HasSameBounds(transferredTrim.DomainStart, transferredTrim.DomainEnd)).IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(overlap, Tolerance, out _)).IsTrue();
        var originalTrim = Trim(stock, tangentUse).ParameterCurve;
        foreach (var id in new[] { tangent, overlap })
        {
            var use = rounded.GetRadialEdgeUses(id).ToArray().Single(item => item.Face == tangentUse.Face);
            var clipped = Trim(rounded, use).ParameterCurve as BoundedUvCurve ?? throw new InvalidOperationException("The bore must keep its trim clock.");
            await Assert.That(clipped.Source).IsSameReferenceAs(originalTrim is BoundedUvCurve bounded ? bounded.Source : originalTrim);
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }

        var edgeAtLip = geometry.NearRib.Evaluate(geometry.ShelfStation!.Value);
        var lowerRib = FindEdge(result, terminal, edgeAtLip);
        var upperRib = FindEdge(result, edgeAtLip, new(20, radius, 10));
        await Assert.That(result.GetRadialEdgeUses(upperRib).ToArray().Any(use => use.Face == geometry.NearOwner)).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(lowerRib).ToArray().Any(use => use.Face.Index == stock.Faces.Length + 1)).IsTrue();
        var lip = stock.GetEdge(geometry.Lip);
        var keptLip = rounded.GetEdge(geometry.Lip);
        var newLipId = FindEdge(rounded, edgeAtLip, new(20, 0, 8));
        await Assert.That(newLipId).IsNotEqualTo(geometry.Lip);
        var newLip = rounded.GetEdge(newLipId);
        var lipContact = stock.ClosestPointOnEdge(geometry.Lip, edgeAtLip, 0)?.EdgeParameter ??
            throw new InvalidOperationException("Both lip pieces must keep the original edge clock.");
        await Assert.That(keptLip.Curve).IsSameReferenceAs(lip.Curve);
        await Assert.That(newLip.Curve).IsSameReferenceAs(lip.Curve);
        await Assert.That(keptLip.Interval.Length + newLip.Interval.Length).IsEqualTo(lip.Interval.Length).Within(1e-14);
        await Assert.That(keptLip.Interval.Contains(lipContact) && newLip.Interval.Contains(lipContact)).IsTrue();
        var shelfUse = stock.GetRadialEdgeUses(geometry.Lip).ToArray().Single(use => use.Face != geometry.NearOwner);
        var shelfTrim = Trim(stock, shelfUse).ParameterCurve;
        foreach (var id in new[] { geometry.Lip, newLipId })
        {
            var use = rounded.GetRadialEdgeUses(id).ToArray().Single(item => item.Face == shelfUse.Face);
            var clipped = Trim(rounded, use).ParameterCurve as BoundedUvCurve ??
                throw new InvalidOperationException("The shelf must keep both parts of its original lip trim.");
            await Assert.That(clipped.Source).IsSameReferenceAs(shelfTrim is BoundedUvCurve bounded ? bounded.Source : shelfTrim);
            await Assert.That(rounded.GetEdge(id).Interval.HasSameBounds(clipped.DomainStart, clipped.DomainEnd)).IsTrue();
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }

        async Task CheckPreparedLift(BrepFaceId owner, BSplineCurve rib, BSplineCurve trim, Bounds2d domain)
        {
            var plane = stock.GetFace(owner).Plane ?? throw new InvalidOperationException("The terminal face must retain its original chart.");
            await Assert.That(rib.TryBoundLiftGap(trim, plane.CreatePatch(domain), out var gap, resolution: Tolerance / 16,
                sufficientBound: Tolerance) && gap <= Tolerance).IsTrue();
        }
    }

    [Test]
    [Arguments(1.5d)]
    [Arguments(3d)]
    [Arguments(4d)]
    public async Task Should_publish_the_selected_hole_end_round_on_the_original_owners(double radius)
    {
        var source = ReadPocketStock(MakePocketStock(), out var stock);
        var before = JsonSerializer.Serialize(stock);
        var guide = FindEdge(source, new(0, 0, 10), new(20, 0, 10));
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(guide, radius)], out var made, out var faces, out var refusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(faces.SequenceEqual([new BrepFaceId(source.Faces.Length)])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
        if (made is null)
            throw new InvalidOperationException("The selected round must publish one strict portable body.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(made)) ??
            throw new InvalidOperationException("The round must survive portable exchange.");
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(7_680 - 16 * Math.PI - 20 * radius * radius * (1 - Math.PI / 4)).Within(2e-6);
        var face = result.GetFace(faces[0]);
        await Assert.That(face.SurfaceLabel is CylinderFaceLabel label && label.Radius == radius).IsTrue();
        var edges = result.GetFaceEdgeIds(faces[0]);
        await Assert.That(edges.Length).IsEqualTo(radius > 2 ? 5 : 4);
        foreach (var id in edges)
        {
            var uses = result.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses.All(use => Trim(result, use).ParameterCurve is { } trim &&
                result.GetEdge(id).Interval.HasSameBounds(trim.DomainStart, trim.DomainEnd))).IsTrue();
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }
    }

    [Test]
    public async Task Should_refuse_the_hole_end_when_the_other_tangent_trim_is_missing()
    {
        var stock = ReadPocketStock(MakePocketStock(), out _);
        var guide = FindEdge(stock, new(0, 0, 10), new(20, 0, 10));
        var tangent = FindEdge(stock, new(20, 0, 0), new(20, 0, 8));
        var bore = stock.GetRadialEdgeUses(tangent).ToArray().Single(use => stock.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel);
        var loopId = stock.GetFace(bore.Face).Loops[bore.LoopIndex];
        var loops = stock.Loops.ToArray();
        var old = loops[loopId.Index];
        var trims = Enumerable.Range(0, old.TrimCount).Select(old.GetTrim).ToArray();
        trims[bore.TrimIndex] = trims[bore.TrimIndex] with { ParameterCurve = null! };
        var replacement = loops[loopId.Index] = new(trims);
        var radial = Enumerable.Range(0, stock.Edges.Length).Select(stock.GetAuthoredRadialUses).ToArray();
        var malformed = new Brep(stock.Vertices.ToArray(), stock.Edges.ToArray(), loops, stock.Faces.ToArray(),
            stock.Shells.ToArray(), stock.Regions.ToArray(), radial, tolerance: stock.Tolerance);

        // The generic gap helper still has the front-side occurrence. The round requires both.
        await Assert.That(malformed.TryBoundEdgeTrimGap(tangent, Tolerance, out _)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPreparePocketHoleRoundEnd(malformed, guide, 3, Tolerance, out var geometry)).IsFalse();
        await Assert.That(geometry).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(malformed, guide, 3, out var rounded, out _, Tolerance)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(malformed.GetLoop(loopId)).IsSameReferenceAs(replacement);
        await Assert.That(Trim(malformed, bore).ParameterCurve).IsNull();
        await Assert.That(malformed.GetEdge(tangent)).IsEqualTo(stock.GetEdge(tangent));
    }

    private static Brep ReadPocketStock(Brep body, out BrepRecord record)
    {
        record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static Brep MakePocketStock()
    {
        var frame = Frame3d.Identity;
        var block = BrepPrimitives.CreateBox(frame, 40, 20, 10);
        var pocket = BrepPrimitives.CreateBox(frame.Translate(new(20, -1, 8)), 21, 9, 3);
        var recess = Brep.Boolean(block, pocket, BrepBooleanOperation.Difference);
        var holeFrame = frame.Translate(new(22, 0, -5));
        return Brep.Boolean(recess, BrepPrimitives.CreateCylinder(holeFrame, 2, 20), BrepBooleanOperation.Difference);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d first, Point3d last) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            var a = body.GetVertex(edge.StartVertex!.Value).Point;
            var b = body.GetVertex(edge.EndVertex!.Value).Point;
            return Close(a, first) && Close(b, last) || Close(a, last) && Close(b, first);
        });

    private static BrepTrim Trim(Brep body, BrepEdgeUseReference use) => body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool Close(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= Tolerance;

    private static async Task Near(Point3d first, Point3d second) =>
        await Assert.That(first.OffsetFrom(second).Length).IsLessThanOrEqualTo(Tolerance);
}
