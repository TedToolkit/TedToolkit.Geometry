// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the original short rib and frustum sweeps in SolidCore #19724.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class NativeShortRibSweepTests
{
    private static readonly Vector3d Axis = new(1, 0, 0);
    private static readonly Point3d[] ShortRibProfile =
    [
        new(18.0, 28.343874018, -2.979061203),
        new(26.743129, 33.170913336, -3.486403479),
        new(27.370857, 30.673754386, -3.223941497)
    ];

    [Test]
    public async Task Should_keep_the_partial_revolution_orbits_at_the_original_cap_stations()
    {
        var profile = ShortRibProfile;
        var curves = Profile(profile);
        var solid = BrepPrimitives.CreateRotationalSweep(curves, default, Axis, 12, capEnds: true);
        var read = ReadStrict(solid);
        foreach (var snapshot in new[] { solid, read })
        {
            await Assert.That((snapshot.Faces.Length, snapshot.Edges.Length, snapshot.Vertices.Length, snapshot.Loops.Length))
                .IsEqualTo((5, 9, 6, 5));
            await Assert.That(snapshot.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That(snapshot.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(snapshot.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(snapshot.GetVolume(1e-9)).IsEqualTo(80.89282898997035).Within(1e-9);
            foreach (var face in new[] { 1, 2, 3 })
            {
                var form = snapshot.GetFace(new(face)).Surface;
                await Assert.That(form.TryRecognizeAnalyticSupport(0, out var support) &&
                    support is { IsCertified: true, Support: ConeSurface3d }).IsTrue();
            }
            for (var i = 0; i < 3; i++)
            {
                var id = new BrepEdgeId(6 + i);
                var edge = snapshot.GetEdge(id);
                if (edge is not { StartVertex: { } start, EndVertex: { } end, Curve: BSplineCurve orbit })
                    throw new InvalidOperationException("A partial revolution must keep the generated point orbit and both stations.");
                var origin = new Point3d(profile[i].X, 0, 0);
                var radial = profile[i].OffsetFrom(origin);
                if (!Frame3d.TryCreate(origin, radial, Axis.Cross(radial), out var frame))
                    throw new InvalidOperationException("The original radial orbit frame must be regular.");
                var unbound = new CircularArc3d(new(frame, radial.Length), 0, 12 * (Math.PI / 180)).ToBSplineCurve();
                await Assert.That(orbit.Degree).IsEqualTo(unbound.Degree);
                await Assert.That(orbit.Knots.SequenceEqual(unbound.Knots)).IsTrue();
                await Assert.That(orbit.Weights.SequenceEqual(unbound.Weights)).IsTrue();
                await Assert.That(orbit.ControlPoints[1..^1].SequenceEqual(unbound.ControlPoints[1..^1])).IsTrue();
                await Assert.That(snapshot.GetVertex(start).Point).IsEqualTo(profile[i]);
                await Assert.That(orbit.Evaluate(edge.Interval.Min)).IsEqualTo(snapshot.GetVertex(start).Point);
                await Assert.That(orbit.Evaluate(edge.Interval.Max, SplineKnotSide.Left)).IsEqualTo(snapshot.GetVertex(end).Point);
                await Assert.That(edge.Tolerance).IsEqualTo(0d);
                await Assert.That(snapshot.GetVertex(end).Tolerance).IsEqualTo(0d);
                await Assert.That(snapshot.CheckEdgeGeometry(id, checkFaceGaps: true).Issues).IsEqualTo(BrepEdgeGeometryIssues.None);
                await Assert.That(snapshot.TryBoundEdgeTrimGap(id, 1e-8, out var wholeLift)).IsTrue();
                await Assert.That(wholeLift).IsLessThanOrEqualTo(1e-8);
            }
        }
        for (var i = 0; i < curves.Length; i++)
        {
            await Assert.That(curves[i].ControlPoints[0]).IsEqualTo(profile[i]);
            await Assert.That(curves[i].ControlPoints[^1]).IsEqualTo(profile[(i + 1) % profile.Length]);
        }
    }

    [Test]
    public async Task Should_keep_the_full_frustum_revolution_closed_on_its_original_seam()
    {
        var frustum = BrepPrimitives.CreateRotationalSweep(Profile([default, new(0, 0, -24), new(48, 0, -36), new(48, 0, 0)]),
            default, Axis, 360, capEnds: true);
        var read = ReadStrict(frustum);
        await Assert.That((read.Faces.Length, read.Edges.Length, read.Vertices.Length, read.Loops.Length)).IsEqualTo((3, 3, 2, 3));
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(read.GetVolume(1e-9)).IsEqualTo((Math.PI * 48 / 3) * (24 * 24 + 24 * 36 + 36 * 36)).Within(1e-7);
        var ring = read.ClosestEdgeTo(new Point3d(0, 24, 0));
        if (ring is not { Edge: { } id, Distance: < 1e-8 } || read.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end })
            throw new InvalidOperationException("The native unrelated rim must remain a closed seam edge.");
        await Assert.That(start).IsEqualTo(end);
    }

    [Test]
    public async Task Should_keep_the_same_open_sweep_when_the_profile_cannot_supply_caps()
    {
        var open = Profile(ShortRibProfile)[..2];
        var ordinary = BrepPrimitives.CreateRotationalSweep(open, default, Axis, 12);
        var capRequested = BrepPrimitives.CreateRotationalSweep(open, default, Axis, 12, capEnds: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(capRequested)))
            .IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(ordinary)));
        await Assert.That(capRequested.IsManifoldSolid).IsFalse();
    }

    private static BSplineCurve[] Profile(Point3d[] points) =>
        Enumerable.Range(0, points.Length).Select(i => new LineSegment3d(points[i], points[(i + 1) % points.Length]).ToBSplineCurve()).ToArray();

    private static Brep ReadStrict(Brep stock)
    {
        var raw = BrepConverter.ToRecordWithRadialUses(stock);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(raw)) ??
            throw new InvalidOperationException("The pinned sweep must survive JSON readback.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(exchanged, validateTopology: true);
    }
}
