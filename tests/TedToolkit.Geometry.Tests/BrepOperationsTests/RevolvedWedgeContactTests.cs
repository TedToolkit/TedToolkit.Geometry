// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the Ring and Wedge operands of solidcore/tests/round_end_past_side_edge.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RevolvedWedgeContactTests
{
    private const double Tolerance = 1e-8;

    [Test]
    public async Task Should_prove_two_opposed_bands_in_the_original_revolved_charts()
    {
        var (ring, wedge) = CreateStock();
        var ringRecord = Snapshot(ring);
        var wedgeRecord = Snapshot(wedge);
        var accepted = ring.TryReadRevolvedWedgeContact(wedge, Tolerance, default, out var contact);
        await Assert.That(accepted).IsTrue();
        if (contact is null)
            throw new InvalidOperationException("The matched cone and torus must give two opposed contact bands.");

        await Assert.That((contact.Cone.Ring.Face.Index, contact.Cone.Wedge.Face.Index)).IsEqualTo((5, 1));
        await Assert.That((contact.PreviousRound.Ring.Face.Index, contact.PreviousRound.Wedge.Face.Index)).IsEqualTo((0, 4));
        await Assert.That((contact.FirstCap.Face.Index, contact.LastCap.Face.Index)).IsEqualTo((0, 5));
        await Assert.That((contact.WedgeGuide.First.Use.Face.Index, contact.WedgeGuide.Second.Use.Face.Index)).IsEqualTo((1, 2));
        await Assert.That((contact.RingCylinderRim.Second.Use.Face.Index, contact.WedgeCylinderRim.Second.Use.Face.Index)).IsEqualTo((1, 3));
        await Assert.That(contact.Cone.Map.TargetDomain.Min.Y).IsEqualTo(5d / 7).Within(1e-13);
        await Assert.That(contact.Cone.Map.TargetDomain.Max.Y).IsEqualTo(1d);
        await Assert.That(contact.PreviousRound.Map.TargetDomain.V).IsEqualTo(new ParameterInterval(0, 1));
        await CheckBand(contact.Cone);
        await CheckBand(contact.PreviousRound);

        await CheckClock(ring, contact.RingTangentRim, 4);
        await CheckClock(ring, contact.RingCylinderRim, 5);
        await CheckClock(wedge, contact.WedgeTangentRim, 8);
        await CheckClock(wedge, contact.WedgeGuide, 9);
        await CheckClock(wedge, contact.WedgeCylinderRim, 11);
        await CheckClock(wedge, contact.FirstCap.ConeSide, 0);
        await CheckClock(wedge, contact.LastCap.ConeSide, 4);
        await CheckClock(wedge, contact.FirstCap.ToroidalSide, 3);
        await CheckClock(wedge, contact.LastCap.ToroidalSide, 7);

        await Assert.That(contact.RingTrims.Select(trim => (trim.WedgeEdge.Index, trim.RingFace.Index))
            .SequenceEqual([(8, 5), (8, 0), (9, 5), (11, 0), (11, 1)])).IsTrue();
        foreach (var trim in contact.RingTrims)
        {
            var edge = wedge.GetEdge(trim.WedgeEdge);
            var mid = trim.Parameters.Evaluate(edge.Interval.Midpoint);
            var owner = ring.GetFace(trim.RingFace).Surface;
            await Assert.That(new ParameterInterval(trim.Parameters.DomainStart, trim.Parameters.DomainEnd)).IsEqualTo(edge.Interval);
            await Assert.That(mid.X).IsEqualTo(.08527034435052727).Within(1e-12);
            await Assert.That(owner.Evaluate(mid.X, mid.Y).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Midpoint)).Length)
                .IsLessThan(1e-10);
            await Assert.That(trim.Gap).IsLessThanOrEqualTo(Tolerance);
        }
        await Assert.That(Snapshot(ring)).IsEqualTo(ringRecord);
        await Assert.That(Snapshot(wedge)).IsEqualTo(wedgeRecord);

        async Task CheckBand(Brep.RevolvedWedgeBand band)
        {
            var start = band.Map.Map(new(0, .5));
            var end = band.Map.Map(new(1, .5));
            var middle = band.Map.Map(new(.5, .5));
            await Assert.That(band.Gap).IsLessThan(1e-11);
            await Assert.That(band.Map.ReversesOrientation).IsTrue();
            await Assert.That(band.Map.IsAffine).IsFalse();
            await Assert.That(band.RingNormalAngles.Max).IsLessThan(Math.PI / 2);
            await Assert.That(band.WedgeNormalAngles.Min).IsGreaterThan(Math.PI / 2);
            await Assert.That(start.X).IsEqualTo(.0717886264701656).Within(1e-12);
            await Assert.That(end.X).IsEqualTo(.09859796024522724).Within(1e-12);
            await Assert.That(middle.X - .5 * (start.X + end.X)).IsGreaterThan(7e-5);
            var ringOk = ring.TryGetFaceNormalAtUv(band.Ring, middle, out var a);
            var wedgeOk = wedge.TryGetFaceNormalAtUv(band.Wedge, new(.5, .5), out var b);
            await Assert.That(ringOk && wedgeOk).IsTrue();
            await Assert.That(a.Direction.Dot(b.Direction)).IsLessThan(-.99999999999);
        }
    }

    [Test]
    public async Task Should_refuse_a_wedge_with_only_the_previous_torus_in_contact()
    {
        var (ring, wedge) = CreateStock(guideRadius: 50.005);
        await Assert.That(ring.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wedge.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wedge.CheckOutwardSolid().IsOutward).IsTrue();
        var torus = ring.GetFace(new(0)).Surface.CoverCoincidentSurface(wedge.GetFace(new(4)).Surface, 1e-10,
            allowWrappedSeams: false);
        await Assert.That(torus.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        var before = Snapshot(wedge);
        await Assert.That(ring.TryReadRevolvedWedgeContact(wedge, Tolerance, default, out var trial)).IsFalse();
        await Assert.That(trial).IsNull();
        await Assert.That(Snapshot(wedge)).IsEqualTo(before);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_the_ring_and_wedge_with_original_outside_orbits(bool reverse)
    {
        var (ring, wedge) = CreateStock();
        var ringRecord = Snapshot(ring);
        var wedgeRecord = Snapshot(wedge);
        var (first, second) = reverse ? (wedge, ring) : (ring, wedge);
        var stock = Brep.Boolean(first, second, BrepBooleanOperation.Union, Tolerance);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length)).IsEqualTo((11, 23, 14, 13));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(Snapshot(ring)).IsEqualTo(ringRecord);
        await Assert.That(Snapshot(wedge)).IsEqualTo(wedgeRecord);

        foreach (var held in new[] { new BrepFaceId(2), new BrepFaceId(3), new BrepFaceId(4) })
        {
            await Assert.That(stock.GetFace(held)).IsSameReferenceAs(ring.GetFace(held));
            foreach (var loop in ring.GetFace(held).Loops.ToArray())
                await Assert.That(stock.GetLoop(loop)).IsSameReferenceAs(ring.GetLoop(loop));
        }

        foreach (var original in new[] { new BrepEdgeId(4), new BrepEdgeId(5) })
        {
            var old = ring.GetEdge(original);
            var kept = Enumerable.Range(0, stock.Edges.Length).Select(index => new BrepEdgeId(index))
                .Where(id => ReferenceEquals(stock.GetEdge(id).Curve, old.Curve))
                .OrderBy(id => stock.GetEdge(id).Interval.Min).ToArray();
            if (kept is not [var low, var high])
                throw new InvalidOperationException("Only the two outside portions of each original orbit must remain.");
            await Assert.That(stock.GetEdge(low).Interval.Min).IsEqualTo(old.Interval.Min);
            await Assert.That(stock.GetEdge(low).Interval.Max).IsEqualTo(.0717886264701656).Within(1e-12);
            await Assert.That(stock.GetEdge(high).Interval.Min).IsEqualTo(.09859796024522724).Within(1e-12);
            await Assert.That(stock.GetEdge(high).Interval.Max).IsEqualTo(old.Interval.Max);
            foreach (var edge in kept)
                foreach (var use in stock.GetRadialEdgeUses(edge).ToArray())
                {
                    var owner = stock.GetFace(use.Face).Surface;
                    var originalUse = ring.GetRadialEdgeUses(original).ToArray()
                        .Single(item => ReferenceEquals(ring.GetFace(item.Face).Surface, owner));
                    var oldTrim = ReadTrim(ring, originalUse).ParameterCurve;
                    if (ReadTrim(stock, use).ParameterCurve is not BoundedUvCurve target)
                        throw new InvalidOperationException("The held UV line must retain its original chart and clock.");
                    await Assert.That(target.Source).IsSameReferenceAs(oldTrim);
                    await Assert.That(stock.GetEdge(edge).Interval.HasSameBounds(target.DomainStart, target.DomainEnd)).IsTrue();
                }
        }

        var originalGuide = wedge.GetEdge(new(9));
        var selected = Enumerable.Range(0, stock.Edges.Length).Select(index => new BrepEdgeId(index))
            .Single(id => ReferenceEquals(stock.GetEdge(id).Curve, originalGuide.Curve));
        var guide = stock.GetEdge(selected);
        await Assert.That(guide.Interval).IsEqualTo(originalGuide.Interval);
        await Assert.That(stock.TryBoundEdgeTrimGap(selected, Tolerance, out _)).IsTrue();
        await Assert.That(stock.GetEdgeConvexityAtVertex(selected, guide.StartVertex!.Value, 1e-6) is false).IsTrue();
        await Assert.That(stock.GetEdgeConvexityAtVertex(selected, guide.EndVertex!.Value, 1e-6) is false).IsTrue();
        await Assert.That(stock.Edges.ToArray().Any(edge => ReferenceEquals(edge.Curve, wedge.GetEdge(new(8)).Curve))).IsFalse();

        var record = BrepConverter.ToRecordWithRadialUses(stock);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var reconstructed = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(reconstructed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(reconstructed.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(reconstructed.GetMaterialCensus()).IsEqualTo((1, 0));
        var volume = ring.GetVolume(1e-9) + wedge.GetVolume(1e-9);
        await Assert.That(reconstructed.GetVolume(1e-9)).IsEqualTo(volume).Within(3e-7);
        var portable = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(first),
            BrepConverter.ToRecordWithRadialUses(second), BrepBooleanOperation.Union, Tolerance);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var readPortable = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(readPortable.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(readPortable.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(readPortable.GetVolume(1e-9)).IsEqualTo(volume).Within(3e-7);
        await Assert.That(IsMaterial(reconstructed, At(5, 63, 30))).IsTrue();
        await Assert.That(IsMaterial(reconstructed, At(-2, 47.5, 30))).IsTrue();
        await Assert.That(IsMaterial(reconstructed, At(-2, 47.5, 20))).IsFalse();

        static Point3d At(double x, double radius, double angle)
        {
            var (sin, cos) = Math.SinCos(angle * Math.PI / 180);
            return new(x, radius * cos, radius * sin);
        }
    }

    [Test]
    public async Task Should_decline_a_lower_meridian_outside_the_proved_layout_even_when_both_bands_match()
    {
        var (ring, wedge) = CreateStock(lowerKink: new(-4.1, 45));
        await Assert.That(wedge.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wedge.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(ring.TryReadRevolvedWedgeContact(wedge, Tolerance, default, out _)).IsTrue();
        var before = Snapshot(wedge);
        await Assert.That(Brep.TryStageRevolvedWedgeStock(ring, wedge, Tolerance, default)).IsNull();
        await Assert.That(Snapshot(wedge)).IsEqualTo(before);
    }

    private static async Task CheckClock(Brep body, Brep.RevolvedWedgeEdgeClock clock, int original)
    {
        await Assert.That(clock.Id.Index).IsEqualTo(original);
        await Assert.That(clock.Edge.Curve).IsSameReferenceAs(body.GetEdge(clock.Id).Curve);
        await Assert.That(clock.Edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(clock.LiftGap).IsLessThanOrEqualTo(Tolerance);
        foreach (var occurrence in new[] { clock.First, clock.Second })
        {
            var face = body.GetFace(occurrence.Use.Face);
            var loop = body.GetLoop(face.Loops[occurrence.Use.LoopIndex]);
            var source = loop.GetTrim(occurrence.Use.TrimIndex);
            await Assert.That(occurrence.Trim.ParameterCurve).IsSameReferenceAs(source.ParameterCurve);
            await Assert.That(occurrence.Trim.IsReversed).IsEqualTo(source.IsReversed);
            await Assert.That(new ParameterInterval(source.ParameterCurve.DomainStart, source.ParameterCurve.DomainEnd))
                .IsEqualTo(clock.Edge.Interval);
        }
    }

    private static string Snapshot(Brep body)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return JsonSerializer.Serialize(record);
    }

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id ? !body.GetRegion(id).IsVoid :
            throw new InvalidOperationException("The section probe must identify either solid or exterior material.");

    internal static (Brep Ring, Brep Wedge) CreateStock(double guideRadius = 50, Point2d? lowerKink = null)
    {
        const double tx = -4, tr = 46;
        var cx = tx + .5 / Math.Sqrt(2);
        var cr = tr - .5 / Math.Sqrt(2);
        var ex = cx - .5;
        var turn = 242 * Math.PI / 180;
        var axis = new Vector3d(1, 0, 0);
        var ring = BrepPrimitives.CreateRotationalSweep(Profile([(tx, tr), (10, 60), (10, 70), (-10, 70), (-10, cr), (ex, cr)]),
            default, axis, 360, tolerance: Tolerance);
        var kink = lowerKink ?? new(4 * Math.Cos(turn), 50 + 4 * Math.Sin(turn));
        var wedge = BrepPrimitives.CreateRotationalSweep(
            Profile([(tx, tr), (0, guideRadius), (kink.X, kink.Y), (ex, cr)]),
            default, axis, 10, capEnds: true, tolerance: Tolerance);
        return (ring, wedge.Transform(Transform3d.CreateAxisRotation(default, axis, 25 * Math.PI / 180)));

        BSplineCurve[] Profile((double X, double Radius)[] points)
        {
            Frame3d.TryCreate(new(cx, cr, 0), axis, new(0, 1, 0), out var frame);
            var curves = new BSplineCurve[points.Length];
            for (var index = 1; index < points.Length; index++)
                curves[index - 1] = new LineSegment3d(new(points[index - 1].X, points[index - 1].Radius, 0),
                    new(points[index].X, points[index].Radius, 0)).ToBSplineCurve();
            curves[^1] = new CircularArc3d(new(frame, .5), 3 * Math.PI / 4, Math.PI).ToBSplineCurve().Reverse();
            return curves;
        }
    }
}
