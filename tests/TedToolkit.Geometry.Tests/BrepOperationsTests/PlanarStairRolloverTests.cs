// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the stair_twin_of_four_edges family in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PlanarStairRolloverTests
{
    private const double Tolerance = 5e-7;
    private static readonly Vector3d Axis = new(0, -1, 0);
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_both_rollover_rails_in_their_original_plane_coordinates(bool skew)
    {
        var (cliff, front) = MakeOwners(skew);
        var prepared = ExactRoundBuilder.TryPreparePlanarLedgeRolloverGeometry(default, Axis, Up, 1, .4,
            cliff, front, Tolerance, default, out var proof);
        await Assert.That(prepared).IsTrue();
        if (proof is null)
            throw new InvalidOperationException("The lower planar rollover did not produce both certified sections.");

        var torus = (TorusFaceLabel)proof.Torus.Label;
        await Assert.That(torus.MajorRadius).IsEqualTo(1.4);
        await Assert.That(torus.MinorRadius).IsEqualTo(.4);
        await Assert.That(torus.Frame.ZAxis).IsEqualTo(Axis);
        await Assert.That(torus.Frame.Origin).IsEqualTo(new Point3d(1, -.4, -1));
        await Assert.That(proof.Cliff.Owner).IsSameReferenceAs(cliff);
        await Assert.That(proof.Front.Owner.Plane).IsSameReferenceAs(front.Plane);
        await Assert.That(proof.Front.Owner.Tolerance).IsEqualTo(front.Tolerance);
        await Assert.That(proof.Front.Owner.MassAttribute).IsEqualTo(front.MassAttribute);
        await Assert.That(proof.Front.Owner.FirstSideIsReversed).IsEqualTo(front.FirstSideIsReversed);
        await Assert.That(proof.Front.Owner.Loops.ToArray().SequenceEqual(front.Loops.ToArray())).IsTrue();

        var frontBounds = front.ModeledDomain!.Value;
        var grownBounds = proof.Front.Owner.ModeledDomain!.Value;
        await Assert.That(grownBounds.V.Min < frontBounds.V.Min).IsTrue();
        await Assert.That(grownBounds.U).IsEqualTo(frontBounds.U);
        await Assert.That(grownBounds.V.Max).IsEqualTo(frontBounds.V.Max);
        var originalStation = frontBounds.Min;
        await AssertNear(proof.Front.Owner.Surface.Evaluate(originalStation.X, originalStation.Y),
            front.Surface.Evaluate(originalStation.X, originalStation.Y));

        const double major = 1.4;
        var exit = new Point3d(0, 0, Math.Sqrt(major * major - 1) - 1);
        await AssertNear(proof.Cliff.Curve.ControlPoints[0], new(0, -.4, -1));
        await AssertNear(proof.Cliff.Curve.ControlPoints[^1], exit);
        await AssertNear(proof.Front.Curve.ControlPoints[0], new(1, 0, .4));
        await Assert.That(proof.Front.Curve.ControlPoints[^1]).IsEqualTo(proof.Cliff.Curve.ControlPoints[^1]);
        await Assert.That(proof.Front.TorusParameters.ControlPoints[^1]).IsEqualTo(proof.Cliff.TorusParameters.ControlPoints[^1]);

        await CheckLifts(proof.Front, proof.Torus.Spline);
        await CheckLifts(proof.Cliff, proof.Torus.Spline);

        for (var i = 0; i <= 16; i++)
        {
            var curve = proof.Cliff.Curve;
            var station = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, i / 16d));
            var radius = double.Hypot(1, station.Z + 1);
            var ordinate = Math.Sqrt(Math.Max(0, (radius - 1) * (1.8 - radius))) - .4;
            await Assert.That(station.X).IsEqualTo(0d).Within(1e-10);
            await Assert.That(station.Y).IsEqualTo(ordinate).Within(Tolerance);
        }
    }

    [Test]
    [Arguments(1, 0)]
    [Arguments(.4142135623730951, 0)]
    [Arguments(.4, .001)]
    public async Task Should_refuse_a_crossed_seam_or_a_displaced_cliff(double radius, double cliffOffset)
    {
        var (cliff, front) = MakeOwners(skew: false, cliffOffset);
        var prepared = ExactRoundBuilder.TryPreparePlanarLedgeRolloverGeometry(default, Axis, Up, 1, radius,
            cliff, front, Tolerance, default, out var proof);
        await Assert.That(prepared).IsFalse();
        await Assert.That(proof).IsNull();
    }

    [Test]
    public async Task Should_keep_the_public_equal_radius_refusal_on_the_imprinted_stair()
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var slab = Box(new(0, -10, -10), 10, 20, 10);
        var riser = Box(default, 10, 10, 10);
        var tool = Box(new(-5, 0, 0), 5, 10, 10);
        var stock = Brep.Boolean(slab, riser, BrepBooleanOperation.Union).Imprint(tool);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        stock = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((9, 20, 13));
        await Assert.That(stock.GetVolume()).IsEqualTo(3000d).Within(1e-8);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var before = JsonSerializer.Serialize(record);

        BrepEdgeRound[] selection = [new(Pick(stock, new(0, -5, 0)), 1), new(Pick(stock, new(5, 0, 0)), 1)];
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, selection, out var rounded, out var faces, out _);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);

    private static (BrepFace Cliff, BrepFace Front) MakeOwners(bool skew, double cliffOffset = 0)
    {
        var cliff = skew
            ? new BrepFace(new PlanarSurface3d(new(cliffOffset, 2, -1), new(0, 2, 0), new(0, .5, .5)),
                new(-10, -18, 10, 2), [new(0)])
            : new BrepFace(new PlanarSurface3d(new(cliffOffset, 0, 0), new(0, 1, 0), Up),
                new(-10, -10, 10, 0), [new(0)]);
        var frontDomain = new Bounds2d(-4, 0, 4, 20);
        var frontPlane = skew
            ? new PlanarSurface3d(new(3, 0, 0), new(4, 0, 0), new(1, 0, .5))
            : new PlanarSurface3d(default, new(1, 0, 0), Up);
        var front = new BrepFace(frontPlane, frontDomain, [new(1)], firstSideIsReversed: true,
            massAttribute: new BrepFaceMassAttribute(2, 0)).WithTolerance(2e-8);
        return (cliff, front);
    }

    private static async Task CheckLifts(ExactRoundBuilder.PlanarLedgeRolloverSection section, BSplineSurface torus)
    {
        var curve = section.Curve;
        await Assert.That((section.OwnerParameters.DomainStart, section.OwnerParameters.DomainEnd))
            .IsEqualTo((curve.DomainStart, curve.DomainEnd));
        await Assert.That((section.TorusParameters.DomainStart, section.TorusParameters.DomainEnd))
            .IsEqualTo((curve.DomainStart, curve.DomainEnd));
        var originalChart = section.Owner.Plane!;
        for (var i = 0; i <= 8; i++)
        {
            var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 8d);
            var point = curve.Evaluate(t);
            var ownerUv = section.OwnerParameters.Evaluate(t);
            var torusUv = section.TorusParameters.Evaluate(t);
            await AssertNear(originalChart.Evaluate(ownerUv.X, ownerUv.Y), point);
            await AssertNear(torus.Evaluate(torusUv.X, torusUv.Y), point);
        }
    }

    private static async Task AssertNear(Point3d point, Point3d expected) =>
        await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(Tolerance);
}
