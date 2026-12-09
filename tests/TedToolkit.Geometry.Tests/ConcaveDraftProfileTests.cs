// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the cross profile from solidcore/tests/issue_1776_concave_taper.rs.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ConcaveDraftProfileTests
{
    private static readonly Vector3d Up = new(0, 0, 1);
    private const double Height = 10;
    private const double Angle = 10;

    [Test]
    [Arguments(CurveOffsetCorner.LinearExtension, false, false)]
    [Arguments(CurveOffsetCorner.LinearExtension, true, true)]
    [Arguments(CurveOffsetCorner.CurveExtension, false, true)]
    [Arguments(CurveOffsetCorner.CurveExtension, true, false)]
    [Arguments(CurveOffsetCorner.Fillet, false, false)]
    [Arguments(CurveOffsetCorner.Fillet, true, true)]
    public async Task Should_match_the_native_inward_and_outward_taper_of_a_concave_polygon(
        CurveOffsetCorner corner, bool outward, bool reversed)
    {
        var profile = Array.ConvertAll(Plus(reversed), static line => (ICurve3d)line);
        var original = profile.ToArray();
        var body = BrepPrimitives.CreateExtrusion(profile, Up, Height, new(outward ? -Angle : Angle, corner));
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.IsManifoldSolid).IsTrue();

        var distance = Height * Math.Tan(double.DegreesToRadians(Angle));
        var sign = outward ? 1d : -1d;
        var isRounded = corner == CurveOffsetCorner.Fillet;
        var quadratic = isRounded ? outward ? 2 * Math.PI - 4 : 8 - Math.PI : 4;
        var area = 1300 + sign * 280 * distance + quadratic * distance * distance;
        var volume = Height * (1300 + sign * 140 * distance + quadratic * distance * distance / 3);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(volume).Within(isRounded ? 5e-5 : 1e-7);
        var far = Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index)).Single(face =>
            body.GetFaceEdgeIds(face).All(id =>
            {
                var edge = body.GetEdge(id);
                return edge.StartVertex is { } start && edge.EndVertex is { } end &&
                    body.GetVertex(start).Point.Z == Height && body.GetVertex(end).Point.Z == Height;
            }));
        await Assert.That(body.GetFaceArea(far, 1e-9)).IsEqualTo(area).Within(isRounded ? 5e-6 : 1e-8);
        if (!isRounded)
        {
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((14, 36, 24));
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        }
        await Assert.That(profile.SequenceEqual(original)).IsTrue();
    }

    [Test]
    public async Task Should_preserve_the_open_draft_orientation_with_an_explicit_normal()
    {
        var profile = Plus(reversed: true).Select(line => line.ToBSplineCurve()).ToArray();
        var body = BrepPrimitives.CreateDraftSweep(profile, Height, Angle, caps: SweepEndCaps.None, normal: Up);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((12, 36, 24));
        var far = body.Vertices.ToArray().Where(vertex => vertex.Point.Z == Height).ToArray();
        var expected = 35 - Height * Math.Tan(double.DegreesToRadians(Angle));
        await Assert.That(far.Length).IsEqualTo(12);
        await Assert.That(far.Max(vertex => vertex.Point.X)).IsEqualTo(expected).Within(1e-10);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_keep_the_existing_refusal_when_the_offset_can_change_neighbors()
    {
        var profile = Array.ConvertAll(Plus(reversed: false), static line => (ICurve3d)line);
        await Assert.That(() => BrepPrimitives.CreateExtrusion(profile, Up, Height, new(45, CurveOffsetCorner.CurveExtension)))
            .Throws<NotSupportedException>();
    }

    private static LineSegment3d[] Plus(bool reversed)
    {
        Point3d[] points =
        [
            new(-5, -35, 0), new(5, -35, 0), new(5, -5, 0), new(35, -5, 0), new(35, 5, 0), new(5, 5, 0),
            new(5, 35, 0), new(-5, 35, 0), new(-5, 5, 0), new(-35, 5, 0), new(-35, -5, 0), new(-5, -5, 0),
        ];
        if (reversed)
            Array.Reverse(points);
        return points.Select((point, index) => new LineSegment3d(point, points[(index + 1) % points.Length])).ToArray();
    }
}
