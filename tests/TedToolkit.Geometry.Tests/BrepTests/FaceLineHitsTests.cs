// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FaceLineHitsTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("line-box")]
    [Arguments("line-box-oblique")]
    [Arguments("line-box-coplanar")]
    [Arguments("line-box-miss")]
    [Arguments("line-cylinder")]
    [Arguments("line-cylinder-huge-direction")]
    [Arguments("line-cylinder-seam-along")]
    [Arguments("line-cylinder-tangent")]
    [Arguments("line-cylinder-near-axial")]
    [Arguments("line-cone")]
    [Arguments("line-sphere")]
    [Arguments("line-torus")]
    [Arguments("line-spline-tube")]
    public async Task Should_match_native_isolated_line_contacts(string key)
    {
        var expected = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))[key];
        var (body, through, direction, sideOnly) = ReadCase(key);
        var hits = new List<(BrepFaceId Face, BrepFaceLineHit Hit)>();
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            if (sideOnly && body.GetFace(face).SurfaceLabel is not CylinderFaceLabel)
                continue;
            var contacts = body.GetFaceLineHits(face, through, direction);
            await Assert.That(contacts.Select(hit => hit.Distance).SequenceEqual(contacts.Select(hit => hit.Distance).Order())).IsTrue();
            hits.AddRange(contacts.Select(hit => (face, hit)));
        }

        hits.Sort(static (a, b) => a.Hit.Distance.CompareTo(b.Hit.Distance));
        await Assert.That(hits.Count).IsEqualTo(expected.Length / 4);
        for (var i = 0; i < hits.Count; i++)
        {
            var (face, hit) = hits[i];
            var index = 4 * i;
            await Assert.That(hit.Distance).IsEqualTo(expected[index]).Within(3e-6);
            await Assert.That(hit.Point.OffsetFrom(new(expected[index + 1], expected[index + 2], expected[index + 3])).Length)
                .IsLessThan(3e-6);
            await Assert.That(body.GetFace(face).Surface.Evaluate(hit.SurfaceParameters.X, hit.SurfaceParameters.Y)
                .OffsetFrom(hit.Point).Length).IsLessThan(3e-5);
        }
    }

    [Test]
    [Arguments("nearest-exact", 0d, 0d, 1e-8)]
    [Arguments("nearest-behind", -.125, 0d, .125)]
    [Arguments("nearest-tolerance", -.125, 0d, .25)]
    [Arguments("nearest-outside-tolerance", -.125, 0d, .2499999999)]
    [Arguments("nearest-miss", 0d, 6d, 0d)]
    public async Task Should_choose_the_native_nearest_meeting_after_record_conversion(string key, double x, double y, double tie)
    {
        var expected = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))[key];
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
        var side = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), static face => face.SurfaceLabel is CylinderFaceLabel));
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var through = new Point3d(x, y, 10);

        var hit = BrepOperations.FindNearestFaceLineHit(record, side, through, X, tie);
        await Assert.That(hit.HasValue).IsEqualTo(expected.Length != 0);
        if (hit is { Point: var point })
        {
            await Assert.That(point.OffsetFrom(new(expected[0], expected[1], expected[2])).Length).IsLessThan(3e-6);
            await Assert.That(BrepOperations.GetFaceLineHits(record, side, through, X).Length).IsEqualTo(2);
        }
    }

    [Test]
    public async Task Should_reject_invalid_line_and_tie_arguments()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        await Assert.That(() => body.GetFaceLineHits(new(body.Faces.Length), default, X)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetFaceLineHits(new(0), default, default)).Throws<ArgumentException>();
        await Assert.That(() => body.FindNearestFaceLineHit(new(0), default, X, -1)).Throws<ArgumentOutOfRangeException>();
    }

    private static (Brep Body, Point3d Through, Vector3d Direction, bool SideOnly) ReadCase(string key) => key switch
    {
        "line-cylinder" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20), new(0, 0, 10), new(3, 0, 0), true),
        "line-cylinder-huge-direction" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20), new(0, 3, 10), new(1e200, 0, 0), true),
        "line-cylinder-seam-along" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20), new(5, 0, 10), Z, false),
        "line-cylinder-tangent" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20), new(0, 5, 10), X, true),
        "line-cylinder-near-axial" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20), new(5, 0, 10), new(1e-6, 0, 1), true),
        "line-cone" => (BrepPrimitives.CreateCone(Frame3d.Identity, 6, 2, 8), new(0, 0, 4), X, false),
        "line-sphere" => (BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(1, 2, 3)), 2), new(1.72, 2.96, 3), Z, false),
        "line-torus" => (BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 2), default, X, false),
        "line-spline-tube" => (CreateSplineTube(), new(-20, 3, 4), X, false),
        "line-box-oblique" => (BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10), new(5, 5, 5), new(.6, 0, .8), false),
        _ => (BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10),
            key switch { "line-box-coplanar" => new(5, 5, 10), "line-box-miss" => new(5, 11, 5), _ => new(5, 5, 5) }, X, false),
    };

    internal static Brep CreateSplineTube() => BrepPrimitives.CreateRuledSheet(
        new Circle3d(Frame3d.Identity, 5).ToBSplineCurve(), new Circle3d(Frame3d.Identity.Translate(new(0, 0, 10)), 5).ToBSplineCurve());
}
