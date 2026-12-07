// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the all-hit ray regressions in solidcore/src/query/brep.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tests.BrepTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceHitTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("box-through")]
    [Arguments("box-far-miss")]
    [Arguments("box-overlap-face")]
    [Arguments("box-overlap-edge")]
    [Arguments("box-near-miss")]
    [Arguments("box-vertex")]
    [Arguments("box-edge")]
    [Arguments("box-origin-out")]
    [Arguments("box-huge-direction")]
    [Arguments("box-small-direction")]
    [Arguments("cylinder-chord")]
    [Arguments("cylinder-inside")]
    [Arguments("cylinder-seam")]
    [Arguments("cylinder-seam-reverse")]
    [Arguments("cylinder-grazing")]
    [Arguments("cylinder-tolerance-grazing")]
    [Arguments("cylinder-rim")]
    [Arguments("cylinder-shallow-out")]
    [Arguments("cylinder-shallow-in")]
    [Arguments("cylinder-close-pair")]
    [Arguments("spline-tube-chord")]
    [Arguments("spline-tube-seam")]
    [Arguments("spline-tube-trim-miss")]
    [Arguments("sphere-poles")]
    [Arguments("sphere-seam")]
    [Arguments("sphere-grazing-seam")]
    [Arguments("sphere-origin-off")]
    [Arguments("sphere-outside-near")]
    [Arguments("sphere-outside-far")]
    [Arguments("sphere-tangent-on-seam")]
    [Arguments("sphere-tangent-oblique")]
    [Arguments("sphere-close-on-seam")]
    [Arguments("sphere-close-oblique")]
    [Arguments("torus-four")]
    [Arguments("torus-inner-graze")]
    [Arguments("disjoint-bodies")]
    public async Task Should_match_pinned_ordered_hits_and_face_multiplicity(string key)
    {
        var (body, origin, direction) = ReadFixture(key);
        var record = BrepConverter.ToRecord(body);
        var expected = (await Native(key)).Chunk(5).ToArray();
        var hits = BrepOperations.FindFaceHits(record, origin, direction);
        await Assert.That(hits.Length).IsEqualTo(expected.Length).Because($"{key} yielded {Describe(hits)}");
        direction.TryGetLengthAndDirection(out _, out var unit);
        var managed = BrepConverter.ToKernel(record);
        for (var i = 0; i < hits.Length; i++)
        {
            var hit = hits[i];
            var native = expected[i];
            await Assert.That(hit.Distance).IsEqualTo(native[3]).Within(2e-6).Because($"{key} hit {i}");
            await Assert.That(hit.Point.OffsetFrom(new(native[0], native[1], native[2])).Length).IsLessThanOrEqualTo(2e-6);
            await Assert.That(hit.Point.OffsetFrom(origin.Along(unit, hit.Distance)).Length).IsLessThanOrEqualTo(1e-10);
            var face = managed.ClosestPointOnFace(hit.Face, hit.Point);
            await Assert.That(face!.Value.Distance).IsLessThanOrEqualTo(2 * managed.Tolerance);
            for (var j = i + 1; j < hits.Length; j++)
                await Assert.That(hit.Face == hits[j].Face).IsEqualTo(native[4] == expected[j][4]);
            if (i > 0 && hits[i - 1].Distance == hit.Distance)
                await Assert.That(hits[i - 1].Face.Index).IsLessThan(hit.Face.Index);
        }
    }

    [Test]
    public async Task Should_reject_unrepresentable_searches_and_too_short_directions()
    {
        var body = Box();
        await Assert.That((await Native("invalid-far"))[0]).IsEqualTo(1);
        await Assert.That(() => body.FindFaceHits(new(-1e155, 0, 0), X)).Throws<ArithmeticException>();
        await Assert.That((await Native("invalid-direction"))[0]).IsEqualTo(1);
        await Assert.That(() => body.FindFaceHits(default, new(1e-13, 0, 0))).Throws<ArgumentException>();
        await Assert.That(() => body.FindFaceHits(new(double.NaN, 0, 0), X)).Throws<ArgumentException>();
    }

    private static (Brep Body, Point3d Origin, Vector3d Direction) ReadFixture(string key) => key switch
    {
        "box-through" => (Box(), new(-20, 0, 0), X),
        "box-far-miss" => (Box(), new(20, 0, 0), X),
        "box-overlap-face" => (Box(), new(-20, 0, 5), X),
        "box-overlap-edge" => (Box(), new(-20, 5, 5), X),
        "box-near-miss" => (Box(), new(-20, 5.0005, 0), X),
        "box-vertex" => (Box(), new(1, 1, 1), new(1, 1, 1)),
        "box-edge" => (Box(), new(1, 1, 0), new(1, 1, 0)),
        "box-origin-out" => (Box(), new(5, 0, 0), X),
        "box-huge-direction" => (Box(), new(-20, 0, 0), new(1e200, 0, 0)),
        "box-small-direction" => (Box(), new(-20, 0, 0), new(2e-12, 0, 0)),
        "cylinder-chord" => (Cylinder(), new(-20, 3, 10), X),
        "cylinder-inside" => (Cylinder(), new(0, 3, 10), X),
        "cylinder-seam" => (Cylinder(), new(-20, 0, 10), X),
        "cylinder-seam-reverse" => (Cylinder(), new(20, 0, 10), new(-1, 0, 0)),
        "cylinder-grazing" => (Cylinder(), new(-20, 4.9999, 10), X),
        "cylinder-tolerance-grazing" => (Cylinder(), new(-20, 4.99999, 10), X),
        "cylinder-rim" => (Cylinder(), new(-20, 4.99999, 19.999995), X),
        "cylinder-shallow-out" => (Cylinder(), new(0, 4.997, -20), new(0, .0001, 1)),
        "cylinder-shallow-in" => (Cylinder(), new(0, 5.0005, 5), new(0, -.0001, 1)),
        "cylinder-close-pair" => (BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(X), 4e-4, 1), new(-19, 0, .5), X),
        "spline-tube-chord" => (FaceLineHitsTests.CreateSplineTube(), new(-20, 3, 4), X),
        "spline-tube-seam" => (FaceLineHitsTests.CreateSplineTube(), new(-20, 0, 4), X),
        "spline-tube-trim-miss" => (FaceLineHitsTests.CreateSplineTube(), new(-20, 3, 10.1), X),
        "sphere-poles" => (Sphere(), new(0, 0, -20), Z),
        "sphere-seam" => (Sphere(), new(-20, 0, 0), X),
        "sphere-grazing-seam" => (Sphere(), new(1.99999, 0, -20), Z),
        "sphere-origin-off" => (Sphere(), new(2.000005, 0, 0), X),
        "sphere-outside-near" => (Sphere(), new(2.000005, 0, -20), Z),
        "sphere-outside-far" => (Sphere(), new(2.00002, 0, -20), Z),
        "sphere-tangent-on-seam" => SphereSilhouette(0, 0),
        "sphere-tangent-oblique" => SphereSilhouette(0, .6),
        "sphere-close-on-seam" => SphereSilhouette(1e-7, 0),
        "sphere-close-oblique" => SphereSilhouette(1e-7, .6),
        "torus-four" => (Torus(), new(-20, 0, 0), X),
        "torus-inner-graze" => (Torus(), new(-20, 7.99999, 0), X),
        "disjoint-bodies" => (Brep.Boolean(Box(-5, -5, 0), Sphere(20), BrepBooleanOperation.Union), new(.6, .8, -5), Z),
        _ => throw new ArgumentException("Unrecognized face hit fixture.", nameof(key)),
    };

    private static (Brep, Point3d, Vector3d) SphereSilhouette(double inset, double turn)
    {
        var (sin, cos) = Math.SinCos(turn);
        var h = Math.Sqrt(.5);
        var radius = 2 - inset;
        var foot = new Point3d(cos * h * radius, sin * h * radius, h * radius);
        var unit = new Vector3d(-cos * h, -sin * h, h);
        return (Sphere(), foot.Along(unit, -20), unit);
    }

    private static string Describe(BrepFaceHit[] hits) =>
        string.Join(", ", hits.Select(hit => $"{hit.Face.Index}@{hit.Distance:G17}"));

    private static Brep Box(double x = -5, double y = -5, double z = -5) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), 10, 10, 10);
    private static Brep Cylinder() => BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
    private static Brep Sphere(double z = 0) => BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(0, 0, z)), 2);
    private static Brep Torus() => BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 2);

    private static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("face_hits", "TEDTOOLKIT_FACE_HITS_REFERENCE"))[key];
}
