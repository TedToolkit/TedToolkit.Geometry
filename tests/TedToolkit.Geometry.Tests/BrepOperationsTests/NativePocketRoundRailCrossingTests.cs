// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Checks the real two-contact section before the pocket-blend overlap is assembled in SolidCore #23835.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativePocketRoundRailCrossingTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(1d, -1, 0)]
    [Arguments(1d, 0, 1)]
    [Arguments(1d, 0, -1)]
    [Arguments(.5d, 0, -1)]
    public async Task Should_prove_both_real_original_rail_clocks_and_the_lifted_common_seam(double radius, int dx, int dy)
    {
        var (record, source, wallGuides, boss) = Prepare(radius, dx, dy, -1e-5);
        var before = JsonSerializer.Serialize(record);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        if (!source.TryPreparePocketRoundRailCrossing(wallGuides, boss, Tolerance, default, out var proof))
            throw new InvalidOperationException("The two original rails and the shared seam must be certified.");

        await Assert.That(proof.Radius).IsEqualTo(radius);
        await Assert.That(proof.AnalyticDebit).IsGreaterThan(0);
        await Assert.That(proof.AnalyticDebit).IsLessThan(1e-20);
        await Assert.That(proof.WallLift).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(proof.TorusLift).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(proof.Walls.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(proof.Boss.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(ReferenceEquals(proof.Walls.GetFace(proof.Floor).NurbsForm, source.GetFace(proof.Floor).NurbsForm)).IsTrue();
        await Assert.That(ReferenceEquals(proof.Boss.GetFace(proof.Floor).NurbsForm, source.GetFace(proof.Floor).NurbsForm)).IsTrue();

        var halfSpan = Math.Sqrt(1e-5 * (2 * (5 + radius) - 1e-5));
        var first = new Point3d(dx != 0 ? dx * (20 - radius) : -halfSpan, dy != 0 ? dy * (20 - radius) : -halfSpan, 3);
        var last = new Point3d(dx != 0 ? dx * (20 - radius) : halfSpan, dy != 0 ? dy * (20 - radius) : halfSpan, 3);
        var originalWall = proof.Walls.GetEdge(proof.Line);
        var originalRing = proof.Boss.GetEdge(proof.Circle);
        await Check(proof.First, first, 0);
        await Check(proof.Last, last, 1);
        await Assert.That(Math.Abs(proof.First.LineClock - proof.Last.LineClock)).IsGreaterThan(5e-4);
        await Assert.That(Math.Abs(proof.First.RingClock - proof.Last.RingClock)).IsGreaterThan(.019);
        await Assert.That(proof.Seam.Evaluate(.5).Z - 3d).IsEqualTo(1e-10 / (8 * radius)).Within(3e-15);
        await Assert.That(proof.OnWall.DomainStart).IsEqualTo(proof.Seam.DomainStart);
        await Assert.That(proof.OnTorus.DomainEnd).IsEqualTo(proof.Seam.DomainEnd);
        var angular = proof.OnTorus.Evaluate(.5);
        var trueKnot = proof.Boss.GetFace(proof.Torus).Surface.KnotsU.ToArray().Contains(angular.X);
        await Assert.That(trueKnot).IsTrue();
        await Assert.That(proof.OnTorus.Evaluate(.5, SplineKnotSide.Left)).IsEqualTo(angular);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);

        async Task Check(Brep.PocketCrossingStation cut, Point3d expected, double t)
        {
            await Assert.That(cut.Point.OffsetFrom(expected).Length).IsLessThan(5e-12);
            await Assert.That((originalWall.Interval.Min < cut.LineClock && cut.LineClock < originalWall.Interval.Max) &&
                (originalRing.Interval.Min < cut.RingClock && cut.RingClock < originalRing.Interval.Max)).IsTrue();
            await Assert.That(originalWall.Curve.Evaluate(cut.LineClock).OffsetFrom(cut.Point).Length).IsLessThan(1e-12);
            await Assert.That(originalRing.Curve.Evaluate(cut.RingClock).OffsetFrom(cut.Point).Length).IsLessThan(1e-12);
            await Assert.That(proof.Seam.Evaluate(t)).IsEqualTo(cut.Point);
        }
    }

    [Test]
    [Arguments(0d, -1, 0)]
    [Arguments(1e-5, -1, 0)]
    [Arguments(-.25d, -1, 0)]
    [Arguments(-1e-5, 1, 0)]
    public async Task Should_leave_other_contact_branches_untouched(double gap, int dx, int dy)
    {
        var (record, source, walls, boss) = Prepare(1, dx, dy, gap);
        var before = JsonSerializer.Serialize(record);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.TryPreparePocketRoundRailCrossing(walls, boss, Tolerance, default, out var absent)).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeRound[] Walls, BrepEdgeId Boss) Prepare(double r, int dx, int dy, double gap)
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-45, -45, 0)), 90, 90, 8);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, -20, 3)), 40, 40, 8);
        var distance = 15 - (2 * r + gap);
        var center = new Point3d(dx * distance, dy * distance, 2);
        var boss = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(center.OffsetFrom(default)), 5, 6);
        var pocket = BrepOperations.Boolean(Record(plate), Record(cutter), BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The normal pocket subtraction must succeed.");
        var record = BrepOperations.Boolean(pocket, Record(boss), BrepBooleanOperation.Union)
            ?? throw new InvalidOperationException("The actual unrounded boss must join the pocket.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        Point3d[] guides = [new(20, 0, 3), new(-20, 0, 3), new(0, 20, 3), new(0, -20, 3)];
        var round = Array.ConvertAll(guides, point => new BrepEdgeRound(Pick(point), r));
        var circular = Pick(new(center.X - 5 * dy, center.Y + 5 * dx, 3));
        return (record, source, round, circular);

        BrepEdgeId Pick(Point3d point) => source.ClosestEdgeTo(point)?.Edge ?? throw new InvalidOperationException("The original guide was lost.");
        static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);
    }
}
