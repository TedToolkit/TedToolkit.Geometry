// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepAreaEnclosureTests
{
    [Test]
    [Arguments("box")]
    [Arguments("selected-top")]
    [Arguments("repeated-top-relative")]
    [Arguments("disk-sheet")]
    [Arguments("frustum-wall")]
    [Arguments("frustum-tilted")]
    [Arguments("sphere-poles")]
    public async Task Should_enclose_the_analytic_area_and_overlap_the_pinned_result(string key)
    {
        var native = (await SolidCoreReference.ReadObservations("area_enclosure", "TEDTOOLKIT_AREA_ENCLOSURE_REFERENCE"))[key];
        var body = key switch
        {
            "disk-sheet" => BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2),
            "sphere-poles" => BrepPrimitives.CreateSphere(Frame3d.Identity, 2),
            "frustum-wall" => BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 2),
            "frustum-tilted" => BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 2)
                .Transform(new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6))),
            _ => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4),
        };
        var exact = key switch
        {
            "disk-sheet" => 4 * Math.PI,
            "sphere-poles" => 16 * Math.PI,
            "frustum-wall" => 3 * Math.PI * Math.Sqrt(5),
            "frustum-tilted" => Math.PI * (5 + 3 * Math.Sqrt(5)),
            "selected-top" => 6,
            "repeated-top-relative" => 12,
            _ => 52,
        };
        BrepAreaEnclosure area;
        bool certified;
        var relative = key == "repeated-top-relative";
        if (relative || key == "selected-top")
        {
            var top = FindHorizontalFace(body, 4);
            certified = relative ? body.TryGetFaceAreaEnclosureRelative([top, top], native[0], out area)
                : body.TryGetFaceAreaEnclosure([top], native[0], out area);
        }
        else if (key == "frustum-wall")
        {
            var wall = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is ConeFaceLabel));
            certified = body.TryGetFaceAreaEnclosure([wall], native[0], out area);
        }
        else
            certified = body.TryGetSurfaceAreaEnclosure(native[0], out area);

        await Assert.That(certified).IsTrue();
        await Assert.That(native[3]).IsEqualTo(0);
        await Assert.That(native[1]).IsLessThanOrEqualTo(exact);
        await Assert.That(native[2]).IsGreaterThanOrEqualTo(exact);
        await Assert.That(area.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(area.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(area.Lower).IsLessThanOrEqualTo(native[2]);
        await Assert.That(area.Upper).IsGreaterThanOrEqualTo(native[1]);
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached)
            .Because($"the area interval was [{area.Lower:R}, {area.Upper:R}] after {area.Bisections} bisections");
        await Assert.That(area.Width).IsLessThanOrEqualTo(relative ? native[0] * area.Upper : native[0]);
    }

    [Test]
    public async Task Should_subtract_the_hole_from_the_selected_cap()
    {
        var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1, 2, 0, 360);
        var cap = FindHorizontalFace(body, 4);
        await Assert.That(body.TryGetFaceAreaEnclosure([cap], .03, out var area)).IsTrue();
        await Assert.That(area.Lower).IsLessThanOrEqualTo(3 * Math.PI);
        await Assert.That(area.Upper).IsGreaterThanOrEqualTo(3 * Math.PI);
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached);
        await Assert.That(area.Width).IsLessThanOrEqualTo(.03);
    }

    [Test]
    public async Task Should_validate_the_selection_and_preserve_empty_body_and_cancellation_semantics()
    {
        var empty = new Brep([], [], [], [], [], []);
        await Assert.That(empty.TryGetSurfaceAreaEnclosure(.01, out var area)).IsTrue();
        await Assert.That(area.Width).IsEqualTo(0);
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached);
        await Assert.That(() => empty.TryGetFaceAreaEnclosure([], 1, out _)).Throws<ArgumentException>();
        await Assert.That(() => empty.TryGetFaceAreaEnclosure([new(0)], 1, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => empty.TryGetSurfaceAreaEnclosure(double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => empty.TryGetSurfaceAreaEnclosure(1, out _, new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static BrepFaceId FindHorizontalFace(Brep body, double height) =>
        new(Array.FindIndex(body.Faces.ToArray(), face => face.NurbsForm.ControlPoints.ToArray().All(point => point.Z == height)));
}
