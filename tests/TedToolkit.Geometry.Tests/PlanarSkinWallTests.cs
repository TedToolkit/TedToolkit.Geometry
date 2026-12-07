// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays flat_walls_as_planes and its skin integration from the pinned Rust kernel.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSkinWallTests
{
    [Test]
    [Arguments("flat-wall-tilted-rational", 0d)]
    [Arguments("flat-wall-bowed-rational", .001)]
    public async Task Should_recognize_an_oblique_rational_wall_and_keep_a_measurably_bowed_one(string key, double bow)
    {
        var expected = (await ReadNative())[key];
        var made = BrepPrimitives.CreateRectangularSplineSheet(TiltedWall(bow), null);
        var face = new BrepFaceId(0);
        var converted = made.PromotePlanarFaces([face, face]);
        await Assert.That(converted.PlanarFaces.Length).IsEqualTo((int)expected[0]);
        var record = BrepConverter.ToRecordWithRadialUses(converted.Body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var roundTrip = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(record.Faces.Count(f => f.Plane is not null)).IsEqualTo((int)expected[1]);
        await Assert.That(roundTrip.GetSurfaceArea(1e-8)).IsEqualTo(expected[2]).Within(2e-3);
        await Assert.That(roundTrip.Edges.Length).IsEqualTo((int)expected[3]);
        await Assert.That(roundTrip.Vertices.Length).IsEqualTo((int)expected[4]);
        if (bow > 0)
        {
            await Assert.That(ReferenceEquals(converted.Body, made)).IsTrue();
            return;
        }

        var surface = made.GetFace(face).Surface;
        await Assert.That(surface.TryEvaluateNormal(.5, .5, out var before)).IsTrue();
        var plane = roundTrip.GetFace(face).Plane!;
        await Assert.That(plane.AxisU.Cross(plane.AxisV).Dot(before)).IsEqualTo(1d).Within(1e-12);
        await VerifyTrimLift(roundTrip, face, 2e-8);
        for (var i = 0; i < made.Edges.Length; i++)
            await Assert.That(converted.Body.GetRadialEdgeUses(new(i)).SequenceEqual(made.GetRadialEdgeUses(new(i)))).IsTrue();
    }

    [Test]
    [Arguments("flat-wall-loft-stacked", 0d)]
    [Arguments("flat-wall-loft-shifted", 6d)]
    public async Task Should_expose_planar_supports_on_the_flat_loft_walls_and_preserve_caps(string key, double shift)
    {
        var expected = (await ReadNative())[key];
        var loft = BrepPrimitives.CreateLoftWithSquareEnds([Square(0, 5, 0), Square(shift, 5, 8)], 1, 1);
        var record = BrepConverter.ToRecordWithRadialUses(loft);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(record.Faces.Count(face => face.Plane is not null)).IsEqualTo((int)expected[0]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[2]).Within(1e-6);
        for (var i = 0; i < body.Faces.Length; i++)
            if (body.Faces[i].Plane is not null)
                await VerifyTrimLift(body, new(i), 1e-8);
        if (shift == 0)
        {
            var mesh = BrepTessellator.Tessellate(record);
            await Assert.That(mesh.Triangles.Length).IsGreaterThanOrEqualTo(12);
            await Assert.That(mesh.EdgeVertices.All(edge => edge.Length >= 2)).IsTrue();
        }
    }

    [Test]
    [Arguments("flat-wall-sweep-straight", false)]
    [Arguments("flat-wall-sweep-arc", true)]
    public async Task Should_preserve_the_source_wall_indices_for_mixed_planar_and_curved_sweep_supports(string key, bool arc)
    {
        var expected = (await ReadNative())[key];
        var path = arc
            ? new SweepStationPath([new(new SweepPathRotation(default, new(-20, 0, 0), new(0, -1, 0), .8))])
            : new SweepStationPath([new(new LineSegment3d(default, new(0, 0, 10)))]);
        var outcome = BrepPrimitives.CreateControlledSweep(Square(0, 1, 0).AsSpan(), new(0, 0, 1), path);
        var record = BrepConverter.ToRecordWithRadialUses(outcome.Body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(outcome.Walls.Count(wall => record.Faces[wall.Face.Index].Plane is not null)).IsEqualTo((int)expected[0]);
        await Assert.That(outcome.Walls.Length).IsEqualTo((int)expected[1]);
        await Assert.That(outcome.Walls.Select(wall => wall.ProfileCurveIndex).Order().SequenceEqual([0, 1, 2, 3])).IsTrue();
        await Assert.That(outcome.Body.GetSurfaceArea(1e-8)).IsEqualTo(expected[2]).Within(3e-6);
    }

    [Test]
    public async Task Should_keep_a_face_when_a_trim_cannot_be_projected_within_model_tolerance()
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 3, 0), new(4, 0, 0), new(4, 3, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var face = new BrepFaceId(0);
        await Assert.That(sheet.PromotePlanarFaces([face]).PlanarFaces.Length).IsEqualTo(1);
        var precise = sheet.PromotePlanarSkinWalls(1, 0, out var used, default);
        await Assert.That(ReferenceEquals(precise, sheet)).IsTrue();
        await Assert.That(used).IsEqualTo(0d);

        var edges = sheet.Edges.ToArray();
        edges[0] = edges[0] with { Curve = new BSplineCurve(2, [new(0, 0, 0), new(2, 0, .1), new(4, 0, 0)], [0, 0, 0, 1, 1, 1]) };
        var inconsistent = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var retained = inconsistent.PromotePlanarFaces([face]);
        await Assert.That(retained.PlanarFaces.IsEmpty).IsTrue();
        await Assert.That(ReferenceEquals(retained.Body, inconsistent)).IsTrue();
    }

    private static BSplineSurface TiltedWall(double bow)
    {
        var rotation = Transform3d.Identity.Rotate(new(1, 2, 3), double.DegreesToRadians(37)).Translate(new(10000, -20000, 30000));
        Point3d[] points = [new(0, 0, 0), new(0, 900, 0), new(700, 0, bow), new(700, 987.5, bow),
            new(1600, 0, 0), new(1600, 1100, 0)];
        return new(2, 1, Array.ConvertAll(points, rotation.Transform), [0, 0, 0, 1, 1, 1], [0, 0, 1, 1],
            [1, 1.2, .73, .73 * 1.2, 1, 1.2]);
    }

    private static ImmutableArray<ICurve3d> Square(double x, double h, double z)
    {
        Point3d[] points = [new(x - h, -h, z), new(x + h, -h, z), new(x + h, h, z), new(x - h, h, z)];
        return [.. Enumerable.Range(0, 4).Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % 4]))];
    }

    private static async Task VerifyTrimLift(Brep body, BrepFaceId face, double tolerance)
    {
        var entity = body.GetFace(face);
        foreach (var loop in entity.Loops.ToArray())
        {
            foreach (var use in body.GetLoop(loop).Edges.ToArray())
            {
                var edge = body.GetEdge(use.Edge);
                var uv = use.ParameterCurve!;
                await Assert.That(uv.DomainStart).IsEqualTo(edge.Interval.Min);
                await Assert.That(uv.DomainEnd).IsEqualTo(edge.Interval.Max);
                foreach (var fraction in new[] { 0d, .19, .53, .86, 1d })
                {
                    var parameter = edge.Interval.Evaluate(fraction);
                    var at = uv.Evaluate(parameter);
                    var lifted = entity.Plane!.Evaluate(at.X, at.Y);
                    await Assert.That(lifted.OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsEqualTo(0d).Within(tolerance);
                }
            }
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");
}
