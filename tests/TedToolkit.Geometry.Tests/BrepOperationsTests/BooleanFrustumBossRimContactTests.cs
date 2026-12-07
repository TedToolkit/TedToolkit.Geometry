// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore-ops/tests/boolean.rs::a_boss_overhanging_a_frustums_rim_by_exactly_the_tolerance_joins.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class BooleanFrustumBossRimContactTests
{
    private const double Radius = .12;
    private const double Height = .24;
    private const double Zone = 1e-5;
    private const double Phase = .6131;

    /// <summary>Joins the tolerance-band cap contact once while retaining both authored rims and the boss seam.</summary>
    [Test]
    [Arguments(.88, false)]
    [Arguments(.88, true)]
    [Arguments(.880009, false)]
    [Arguments(.880009, true)]
    [Arguments(.88001, false)]
    [Arguments(.88001, true)]
    public async Task Should_join_a_nested_rim_touch_in_either_operand_order(double x, bool reverse)
    {
        var frustum = BrepConverter.ToRecordWithRadialUses(Frustum());
        var boss = BrepConverter.ToRecordWithRadialUses(Boss(x));
        var first = reverse ? boss : frustum;
        var second = reverse ? frustum : boss;
        var firstBefore = JsonSerializer.Serialize(first);
        var secondBefore = JsonSerializer.Serialize(second);
        var record = BrepOperations.Boolean(first, second, BrepBooleanOperation.Union, tolerance: Zone);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var result = BrepConverter.ToKernel(portable, validateTopology: true);

        await Assert.That(JsonSerializer.Serialize(first)).IsEqualTo(firstBefore);
        await Assert.That(JsonSerializer.Serialize(second)).IsEqualTo(secondBefore);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetMaterialCensus().SolidCount).IsEqualTo(1);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((5, 7, 4));
        var volume = Math.PI * (7 + Radius * Radius * Height);
        await Assert.That(result.GetVolume(relativeTolerance: 1e-10)).IsEqualTo(volume).Within(1e-8);

        var cone = FaceWithLabel<ConeFaceLabel>(result);
        var cylinder = FaceWithLabel<CylinderFaceLabel>(result);
        var cap = Enumerable.Range(0, result.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
        {
            var face = result.GetFace(id);
            return face.SurfaceLabel is null && face.Surface.ControlPoints[0].Z == 3;
        });
        await Assert.That(result.GetFace(cap).Loops.Length).IsEqualTo(1);
        await Assert.That(result.GetFace(cap).Plane).IsNull();
        var loop = result.GetLoop(result.GetFace(cap).Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(3);
        var outside = loop.Edges.ToArray().Single(use => Borders(result, use.Edge, cone)).Edge;
        var inside = loop.Edges.ToArray().Where(use => Borders(result, use.Edge, cylinder)).ToArray();
        await Assert.That(inside.Length).IsEqualTo(2);
        var touch = result.GetEdge(outside).StartVertex!.Value;
        await Assert.That(result.GetEdge(outside).EndVertex).IsEqualTo(touch);
        var contact = result.GetVertex(touch);
        await Assert.That(contact.Point.OffsetFrom(new Point3d((1 + x + Radius) / 2, 0, 3)).Length).IsLessThan(1e-12);
        await Assert.That(contact.Tolerance).IsLessThanOrEqualTo(Zone + 1e-12);
        foreach (var use in inside)
        {
            var edge = result.GetEdge(use.Edge);
            await Assert.That(edge.StartVertex == touch || edge.EndVertex == touch).IsTrue();
            var center = new Point3d(x, 0, 3);
            for (var i = 0; i <= 4; i++)
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d));
                await Assert.That(point.OffsetFrom(center).Length).IsEqualTo(Radius).Within(1e-12);
                await Assert.That(point.Z).IsEqualTo(3d).Within(1e-13);
            }
        }
        var bossSeam = new Point3d(x + Radius * Math.Cos(Phase), Radius * Math.Sin(Phase), 3);
        await Assert.That(result.Vertices.ToArray().Any(vertex => vertex.Point.OffsetFrom(bossSeam).Length < 1e-12)).IsTrue();
        await Assert.That(result.GetFaceArea(cap, relativeTolerance: 1e-10)).IsEqualTo(Math.PI * (1 - Radius * Radius)).Within(1e-8);
    }

    /// <summary>Leaves contacts outside the single-touch band and a noncylindrical boss to ordinary Boolean routing.</summary>
    [Test]
    [Arguments(.880011, false)]
    [Arguments(.87998, false)]
    [Arguments(.88001, true)]
    public async Task Should_decline_an_unproved_nested_cap_contact(double x, bool conicalBoss)
    {
        var frustum = Frustum();
        var boss = conicalBoss
            ? BrepPrimitives.CreateCone(BossFrame(x), Radius, Radius / 2, Height)
            : Boss(x);
        await Assert.That(Brep.TryUnionNestedCircularCapContact(frustum, boss, Zone)).IsNull();
        await Assert.That(Brep.TryUnionNestedCircularCapContact(boss, frustum, Zone)).IsNull();
    }

    /// <summary>Refuses a nearly concentric pair whose radial overlap is one zone but whose crossings are far from the touch.</summary>
    [Test]
    public async Task Should_decline_a_tolerance_band_with_distant_circle_crossings()
    {
        const double radius = .99999;
        const double distance = .00002;
        var overlap = distance - (1 - radius);
        var chordDepth = overlap * (1 + radius - distance) / (2 * distance);
        var halfChord = Math.Sqrt(chordDepth * (2 - chordDepth));
        await Assert.That(overlap).IsEqualTo(Zone).Within(1e-14);
        await Assert.That(halfChord).IsGreaterThan(.5);

        var frustum = Frustum();
        var boss = BrepPrimitives.CreateCylinder(BossFrame(distance), radius, Height);
        await Assert.That(Brep.TryUnionNestedCircularCapContact(frustum, boss, Zone)).IsNull();
        await Assert.That(Brep.TryUnionNestedCircularCapContact(boss, frustum, Zone)).IsNull();
    }

    private static bool Borders(Brep body, BrepEdgeId edge, BrepFaceId face) =>
        body.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == face);

    private static BrepFaceId FaceWithLabel<T>(Brep body) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(i => body.GetFace(new(i)).SurfaceLabel is T));

    private static Brep Frustum() => BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 3);

    private static Brep Boss(double x) => BrepPrimitives.CreateCylinder(BossFrame(x), Radius, Height);

    private static Frame3d BossFrame(double x)
    {
        var (sin, cos) = Math.SinCos(Phase);
        return Frame3d.TryCreateOrthonormal(new(x, 0, 3), new(cos, sin, 0), new(-sin, cos, 0), out var frame)
            ? frame
            : throw new InvalidOperationException("The pinned cylinder frame must be representable.");
    }
}
