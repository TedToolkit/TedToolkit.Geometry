// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the upper exit in the convex-first stair of solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeThreeEdgeStairSecondGeometryTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prepare_the_upper_exit_in_the_original_front_and_cliff(bool reverse)
    {
        var body = ReadRolledOnce();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        var line = Pick(body, new(5, 0, 0));
        var s = Math.Sqrt(.5);
        var arc = Pick(body, new(1 - s, 0, -1 + s));
        var seam = Pick(body, new(0, 0, 5));
        var (first, second) = reverse ? (arc, line) : (line, arc);
        var accepted = ExactRoundBuilder.TryPrepareThreeEdgeStairSecond(body, new(first, 1), new(second, 1), Tolerance,
            default, out var proof);
        await Assert.That(accepted).IsTrue();
        if (proof is null)
            throw new InvalidOperationException("The original upper exit and the twin cylinders must certify.");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(before);
        await Assert.That(proof.Cliff.Owner).IsSameReferenceAs(body.GetFace(proof.CliffId));
        await Assert.That(proof.Front.Owner).IsSameReferenceAs(body.GetFace(proof.FrontId));
        await Assert.That(proof.Seam).IsEqualTo(seam);
        var rise = Math.Sqrt(3) - 1;
        await Assert.That(proof.SeamStation).IsEqualTo(rise / 10).Within(1e-12);
        await Assert.That(proof.TopStation).IsEqualTo(1d).Within(1e-12);
        await Assert.That(proof.SideStation).IsEqualTo(1d).Within(1e-12);
        var stockSeam = body.GetEdge(seam);
        await Assert.That(stockSeam.Interval.Min).IsEqualTo(-.1).Within(1e-12);
        await Assert.That(stockSeam.Interval.Max).IsEqualTo(1d);
        await Assert.That(stockSeam.Curve.Evaluate(proof.SeamStation).OffsetFrom(new(0, 0, rise)).Length).IsLessThan(1e-12);

        var torus = (TorusFaceLabel)proof.Torus.Label;
        var straight = (CylinderFaceLabel)proof.Straight.Label;
        await Assert.That((torus.MajorRadius, torus.MinorRadius, straight.Radius)).IsEqualTo((2d, 1d, 1d));
        await Assert.That(torus.Frame.Origin).IsEqualTo(new Point3d(1, -1, -1));
        await Assert.That(torus.Frame.ZAxis).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(straight.Frame.Origin).IsEqualTo(new Point3d(1, -1, 1));
        await Assert.That(straight.Frame.ZAxis).IsEqualTo(new Vector3d(1, 0, 0));
        var q = new Point3d(0, -1, -1);
        var exit = new Point3d(0, 0, rise);
        var h = new Point3d(1, -1, 0);
        var d = new Point3d(1, 0, 1);
        await CheckEnds(proof.Cliff.Curve, q, exit);
        await CheckEnds(proof.Front.Curve, d, exit);
        await CheckEnds(proof.ConvexJoint.Curve, h, q);
        await CheckEnds(proof.StraightJoint.Curve, h, d);

        await CheckSection(proof.Cliff, proof.CliffId, BrepFacePointLocation.Outside);
        await CheckSection(proof.Front, proof.FrontId, BrepFacePointLocation.Interior);
        await CheckJoint(proof.ConvexJoint, body.GetFace(proof.Convex).Surface);
        await CheckJoint(proof.StraightJoint, proof.Straight.Spline);

        // The native outward normal points to the rolling ball center. Use a station
        // strictly between the two cylinders and before the cliff to locate its two sides.
        var uv = proof.Torus.ToSplineParameters(new(Math.PI / 12, Math.PI / 4));
        var point = proof.Torus.Spline.Evaluate(uv.X, uv.Y);
        var outward = NativeOutward(point);
        var material = point.Along(outward, -.05);
        var voidPoint = point.Along(outward, .05);
        await Assert.That(IsMaterial(body, material)).IsFalse();
        await Assert.That(IsMaterial(body, voidPoint)).IsFalse();
        await Assert.That(RolledBallDistance(material)).IsEqualTo(1.05).Within(1e-12);
        await Assert.That(RolledBallDistance(voidPoint)).IsEqualTo(.95).Within(1e-12);

        async Task CheckSection(ExactRoundBuilder.PlanarLedgeRolloverSection section, BrepFaceId owner,
            BrepFacePointLocation location)
        {
            await CheckLift(section.Curve, section.TorusParameters, proof.Torus.Spline);
            await CheckLift(section.Curve, section.OwnerParameters, section.Owner.Surface);
            var range = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
            foreach (var fraction in new[] { .125, .5, .875 })
            {
                var t = range.Evaluate(fraction);
                var ownerUv = section.OwnerParameters.Evaluate(t);
                await Assert.That(body.ClassifyFaceUv(owner, new(ownerUv.X, ownerUv.Y), Tolerance).Location).IsEqualTo(location);
                var normal = await CheckTorusNormal(section.TorusParameters, t);
                var p = proof.Torus.Spline.Evaluate(section.TorusParameters.Evaluate(t).X, section.TorusParameters.Evaluate(t).Y);
                var rho = double.Hypot(p.X - 1, p.Z + 1);
                if (owner == proof.CliffId)
                    await Assert.That(Math.Abs(normal.X)).IsEqualTo((2 - rho) / rho).Within(Tolerance / 2);
                else
                    await Assert.That(normal.Subtract(new(0, -1, 0)).Length).IsLessThan(1e-12);
            }
        }

        async Task CheckJoint(ExactRoundBuilder.ThreeEdgeStairJoint joint, BSplineSurface owner)
        {
            await CheckLift(joint.Curve, joint.TorusParameters, proof.Torus.Spline);
            await CheckLift(joint.Curve, joint.CylinderParameters, owner);
            var t = double.Lerp(joint.Curve.DomainStart, joint.Curve.DomainEnd, .5);
            var normal = await CheckTorusNormal(joint.TorusParameters, t);
            var at = joint.CylinderParameters.Evaluate(t);
            await Assert.That(owner.TryEvaluateNormal(at.X, at.Y, out var held)).IsTrue();
            await Assert.That(Math.Abs(normal.Dot(held))).IsEqualTo(1d).Within(1e-12);
        }

        async Task<Vector3d> CheckTorusNormal(BSplineCurve parameters, double t)
        {
            var at = parameters.Evaluate(t);
            var surface = proof.Torus.Spline;
            await Assert.That(surface.TryEvaluateNormal(at.X, at.Y, out var chartNormal)).IsTrue();
            var p = surface.Evaluate(at.X, at.Y);
            var outwardNormal = NativeOutward(p);
            await Assert.That(chartNormal.Add(outwardNormal).Length).IsLessThan(1e-12);
            return outwardNormal;
        }
    }

    [Test]
    public async Task Should_refuse_a_different_radius_or_unrelated_rib_without_changing_the_body()
    {
        var body = ReadRolledOnce();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        var s = Math.Sqrt(.5);
        var line = Pick(body, new(5, 0, 0));
        var near = Pick(body, new(1 - s, 0, -1 + s));
        var far = Pick(body, new(1 - s, -10, -1 + s));
        foreach (var (arc, radius) in new[] { (near, .4), (far, 1d) })
        {
            var got = ExactRoundBuilder.TryPrepareThreeEdgeStairSecond(body, new(line, radius), new(arc, radius), Tolerance,
                default, out var proof);
            await Assert.That(got).IsFalse();
            await Assert.That(proof).IsNull();
        }
        await Assert.That(() => ExactRoundBuilder.TryPrepareThreeEdgeStairSecond(body, new(line, 1), new(near, 1),
            Tolerance, new(canceled: true), out _)).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(before);
    }

    private static Brep ReadRolledOnce()
    {
        var source = NativeThreeEdgeStairFirstRoundTests.ReadNativeStock();
        var record = BrepConverter.ToRecordWithRadialUses(source);
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(Pick(source, new(0, -5, 0)), 1)],
                out var rounded, out _, out _) || rounded is null)
            throw new InvalidOperationException("The ordinary first convex round must have published its closed cylinder.");
        BrepConverter.ValidateRecord(rounded);
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(rounded, validateTopology: true);
    }

    private static async Task CheckEnds(BSplineCurve curve, Point3d from, Point3d to)
    {
        await Assert.That(curve.Evaluate(curve.DomainStart).OffsetFrom(from).Length).IsLessThan(1e-12);
        await Assert.That(curve.Evaluate(curve.DomainEnd).OffsetFrom(to).Length).IsLessThan(1e-12);
    }

    private static async Task CheckLift(BSplineCurve spatial, BSplineCurve uv, BSplineSurface surface)
    {
        await Assert.That(new ParameterInterval(uv.DomainStart, uv.DomainEnd))
            .IsEqualTo(new ParameterInterval(spatial.DomainStart, spatial.DomainEnd));
        await Assert.That(spatial.TryBoundLiftGap(uv, surface, out var upper, resolution: Tolerance / 64,
            sufficientBound: Tolerance)).IsTrue();
        await Assert.That(upper).IsLessThanOrEqualTo(Tolerance);
    }

    private static Vector3d NativeOutward(Point3d p)
    {
        var offset = new Vector3d(p.X - 1, 0, p.Z + 1);
        var center = new Point3d(1, -1, -1).Along(offset, 2 / offset.Length);
        var normal = center.OffsetFrom(p);
        return normal.Scale(1 / normal.Length);
    }

    private static double RolledBallDistance(Point3d p) => double.Hypot(double.Hypot(p.X - 1, p.Z + 1) - 2, p.Y + 1);

    private static bool IsMaterial(Brep body, Point3d p) =>
        body.ClassifyPoint(p, includeBoundary: false).Region is { } region && !body.GetRegion(region).IsVoid;

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The native guide witness did not select an edge.");
}
