// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacePairAndContactBandTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Down = new(0, 0, -1);

    [Test]
    public async Task Should_match_planar_wall_pairing_and_preserve_the_mid_plane_when_swapped()
    {
        var top = new Plane3d(new(0, 0, 2), Z);
        var bottom = new Plane3d(new(5, -3, 0), Down);
        var half = Math.Sqrt(.5);
        var angle = double.DegreesToRadians(.4);
        Vector3d normal = new(Math.Sin(angle), 0, -Math.Cos(angle));
        foreach (var (key, a, b) in new (string, Plane3d, Plane3d)[]
        {
            ("plane-plate", top, bottom),
            ("plane-reverse", bottom, top),
            ("plane-diagonal", new(new(3 * half, 3 * half, 0), new(10 * half, 10 * half, 0)), new(new(0, 0, 7), new(-half, -half, 0))),
            ("plane-air", new(default, Z), new(top.Origin, Down)),
            ("plane-coplanar", top, new(new(4, 4, 2), Down)),
            ("plane-within-angle", top, new(default, normal)),
            ("plane-shifted-tilt", top, new(new(1000, 0, 1000 * Math.Tan(angle)), normal)),
            ("plane-past-angle", Tilted(.6, top.Origin), bottom),
            ("plane-exact-zone", new(new(0, 0, 1e-5), Z), bottom),
            ("plane-past-zone", new(new(0, 0, 2e-5), Z), bottom),
            ("plane-right-angle", top, new(default, X)),
            ("plane-bad-anchor", top, new(new(double.NaN, 0, 0), Down)),
            ("plane-bad-normal", top, default),
        })
        {
            await Compare(key, () => FacePairOperations.FindPlanarWall(a, b) is { } pair
                ? [1, pair.Thickness, .. Read(pair.MidPlane.Origin), .. Read(pair.MidPlane.Normal)]
                : [0]);
        }
        var result = FacePairQueries.FindPlanarWall(top, bottom)!.Value;
        var reverse = FacePairQueries.FindPlanarWall(bottom, top)!.Value;
        await Assert.That(result.MidPlane.Origin.GetSignedProjection(reverse.MidPlane.Origin, reverse.MidPlane.Normal)).IsEqualTo(0);
        await Assert.That(result.MidPlane.Normal.Dot(reverse.MidPlane.Normal)).IsEqualTo(-1);
        await Assert.That(FacePairQueries.FindPlanarWall(top, bottom, distanceTolerance: 2)).IsNull();
    }

    [Test]
    public async Task Should_match_draft_bisectors_signed_thickness_gradients_and_insets()
    {
        var top = Tilted(4, new(0, 0, 2));
        var bottom = new Plane3d(new(7, 3, 0), Down);
        Point3d far = new(0, 0, 1e308);
        foreach (var (key, a, b) in new (string, Plane3d, Plane3d)[]
        {
            ("draft-wedge", top, bottom),
            ("draft-reversed", bottom, top),
            ("draft-small", Tilted(.4, top.Origin), bottom),
            ("draft-right-angle", top, new(default, new(0, 1, 0))),
            ("draft-far", Tilted(3, far), new(far, Down)),
            ("draft-normal-range", new(top.Origin, new(top.Normal.X * 1e200, 0, top.Normal.Z * 1e200)),
                new(bottom.Origin, new(0, 0, -1e-200))),
            ("draft-overflow", Tilted(3, far), new(new(0, 0, -1e308), Down)),
        })
        {
            await Compare(key, () => FacePairOperations.FindDraftedWall(a, b) is { } pair
                ? [1, pair.AngleRadians, .. Read(pair.Bisector.Origin), .. Read(pair.Bisector.ZAxis),
                    .. Read(pair.Bisector.XAxis), .. Read(pair.Bisector.YAxis)]
                : [0]);
        }
        var intersection = -2 / Math.Tan(double.DegreesToRadians(4));
        Point3d[] stations = [new(intersection, 0, 0), new(intersection - 10, 0, 0), new(intersection + 10, 0, 0), new(0, 0, 1), new(2, 3, 1)];
        foreach (var (key, a, b, points) in new (string, Plane3d, Plane3d, Point3d[])[]
        {
            ("thickness-wedge", top, bottom, stations),
            ("thickness-reversed", bottom, top, stations),
            ("thickness-gap", new(default, Z), new(top.Origin, new(-top.Normal.X, 0, -top.Normal.Z)), stations[3..4]),
            ("thickness-parallel", new(top.Origin, Z), bottom, stations[3..4]),
            ("thickness-nan", top, bottom, [new(0, 0, double.NaN)]),
        })
            await Compare(key, () => FacePairOperations.GetDraftedThickness(a, b, points));
        var gradient = FacePairOperations.GetDraftedThicknessGradient(top, bottom);
        await Compare("draft-gradient", () => Read(gradient));
        await Compare("draft-offset", () => [FacePairOperations.GetDraftedContactOffset(5, double.DegreesToRadians(4))]);
        await Compare("draft-offset-negative", () => [FacePairOperations.GetDraftedContactOffset(5, -double.DegreesToRadians(4))]);
        foreach (var (key, normal, distance) in new (string, Vector3d, double)[]
        {
            ("inset-regular", new(0, 0, 5), .25), ("inset-large", new(0, 0, 1e200), .25),
            ("inset-small", new(0, 0, 1e-200), -.25), ("inset-degenerate", default, 1), ("inset-nan", Z, double.NaN),
        })
        {
            await Compare(key, () =>
            {
                var moved = FacePairOperations.Inset(new(new(1, 2, 3), normal), distance);
                return [.. Read(moved.Origin), .. Read(moved.Normal)];
            });
        }
        var draft = FacePairOperations.FindDraftedWall(top, bottom)!.Value;
        var thickness = FacePairOperations.GetDraftedThickness(top, bottom, stations);
        await Assert.That(gradient.Dot(draft.Bisector.ZAxis)).IsEqualTo(0).Within(1e-12);
        await Assert.That(gradient.Length).IsEqualTo(2 * Math.Tan(draft.AngleRadians / 2)).Within(1e-12);
        await Assert.That(thickness[0]).IsEqualTo(0).Within(1e-12);
        await Assert.That(thickness[1]).IsLessThan(0);
        await Assert.That(thickness[2]).IsGreaterThan(0);
        await Assert.That(thickness[2] - thickness[0]).IsEqualTo(gradient.Dot(new(10, 0, 0))).Within(1e-12);
    }

    [Test]
    public async Task Should_match_cylinder_pairing_material_directions_and_signed_axial_projection()
    {
        var outer = new OrientedCylinderFace(new(new(1, 2, 3), new(0, 0, 3), 10), true);
        var inner = new OrientedCylinderFace(new(new(1, 2, 8), Down, 8), false);
        var tilt = double.DegreesToRadians(.4);
        var (sin, cos) = Math.SinCos(tilt);
        foreach (var (key, a, b) in new (string, OrientedCylinderFace, OrientedCylinderFace)[]
        {
            ("cylinder-wall", outer, inner),
            ("cylinder-reverse", inner, outer),
            ("cylinder-air", outer with { MaterialTowardAxis = false }, inner with { MaterialTowardAxis = true }),
            ("cylinder-same-side", outer, inner with { MaterialTowardAxis = true }),
            ("cylinder-eccentric", outer, new(new(new(1, 2.1, 8), Z, 8), false)),
            ("cylinder-crossed", outer, new(new(outer.Support.Origin, X, 8), false)),
            ("cylinder-within-angle", outer, new(new(outer.Support.Origin, new(sin, 0, cos), 8), false)),
            ("cylinder-offset-anchor", outer, new(new(new(1 + 5 * sin, 2, 3 + 5 * cos), new(sin, 0, cos), 8), false)),
            ("cylinder-within-zone", outer, new(new(outer.Support.Origin, Z, 10 - 5e-6), false)),
            ("cylinder-zero-radius", outer, new(new(inner.Support.Origin, Z, 0), false)),
            ("cylinder-zero-axis", outer, new(new(inner.Support.Origin, default, 8), false)),
        })
        {
            await Compare(key, () => FacePairOperations.FindCylindricalWall(a, b) is { } pair
                ? [1, pair.Thickness, pair.MidCylinder.Radius, .. Read(pair.MidCylinder.Origin), .. Read(pair.MidCylinder.Axis)]
                : [0]);
        }
        foreach (var (key, point, normal) in new (string, Point3d, Vector3d)[]
        {
            ("side-outside", new(11, 2, 5), X), ("side-bore", new(11, 2, 5), new(-1, 0, 0)), ("side-tangent", new(11, 2, 5), Z),
            ("side-axis", new(1, 2, 5), X), ("side-bad-normal", new(11, 2, 5), default),
        })
            await Compare(key, () => [FacePairOperations.IsMaterialTowardAxis(outer.Support.Origin, outer.Support.Axis, point, normal) ? 1 : 0]);
        foreach (var (key, axis, tangent) in new (string, Vector3d, Vector3d)[]
        {
            ("directions-oblique", Z, new(2, 1, 3)), ("directions-along", Z, Down), ("directions-tiny", Z, new(1e-200, 0, 1e-200)),
            ("directions-huge", Z, new(1e200, 0, 1e200)), ("directions-near-axis", Z, new(5e-10, 0, 1)), ("directions-no-axis", default, X),
        })
            await Compare(key, () => FacePairOperations.GetCylinderDirections(axis, tangent).SelectMany(Read).ToArray());
        foreach (var (key, axis, span) in new (string, Vector3d, ParameterInterval)[]
        {
            ("range-reversed", Down, new(2, 6)), ("range-tilted", new(0, 3, 4), new(2, 6)),
            ("range-invalid", Down, new(2, double.PositiveInfinity)),
        })
        {
            await Compare(key, () =>
            {
                var projected = FacePairOperations.ProjectAxialRange(outer.Support.Origin, outer.Support.Axis, inner.Support.Origin, axis, span);
                return [projected.Min, projected.Max];
            });
        }
        var forward = FacePairQueries.FindCylindricalWall(outer, inner)!.Value;
        var reverse = FacePairQueries.FindCylindricalWall(inner, outer)!.Value;
        await Assert.That(forward.Thickness).IsEqualTo(reverse.Thickness);
        await Assert.That(forward.MidCylinder.Radius).IsEqualTo(reverse.MidCylinder.Radius);
        await Assert.That(forward.MidCylinder.Axis.Dot(reverse.MidCylinder.Axis)).IsEqualTo(-1);
    }

    [Test]
    public async Task Should_match_the_continuous_trace_minimum_and_round_caps_of_a_variable_band()
    {
        Point2d axisEnd = new(10, 0);
        var normal = new LinearRadiusBand2d(default, axisEnd, .5, 2);
        foreach (var (key, from, to, band) in new (string, Point2d, Point2d, LinearRadiusBand2d)[]
        {
            ("band-thin", new(0, -40), new(0, 40), new(new(-12, 0), new(12, 0), .1, .1)),
            ("band-variable", new(0, 2), new(10, 2), normal with { LastRadius = 3.5 }),
            ("band-miss", new(0, 2), new(10, 2), normal with { LastRadius = 1.5 }),
            ("band-end-cap", new(12, -3), new(12, 3), normal),
            ("band-first-cap", new(-.5, 3), new(-.5, -3), normal),
            ("band-stationary", new(2, .5), new(2, .5), new(default, axisEnd, 1, 1)),
            ("band-collapsed-miss", new(2, .5), new(2, .5), new(default, default, 1, 3)),
            ("band-collapsed-hit", new(2, 1), new(2, -1), new(default, default, 2, 0)),
            ("band-interior-minimum", new(2, -4), new(8, 4), normal),
            ("band-reversed", new(8, 4), new(2, -4), new(axisEnd, default, 2, .5)),
            ("band-invalid-radius", new(2, .5), new(2, .5), new(default, axisEnd, -1, 3)),
            ("band-invalid-point", new(2, .5), new(double.NaN, 0), new(default, axisEnd, 1, 1)),
        })
        {
            var hit = band.FindContact(from, to);
            await Compare(key, () => hit is { } p ? [1, p.X, p.Y] : [0]);
            if (hit is { } contact)
            {
                await Assert.That(contact.OffsetFrom(from).Cross(to.OffsetFrom(from))).IsEqualTo(0).Within(1e-10);
                var axis = band.Last.OffsetFrom(band.First);
                var u = axis.LengthSquared > 0 ? Math.Clamp(contact.OffsetFrom(band.First).Dot(axis) / axis.LengthSquared, 0, 1) : 0;
                var nearest = new Point2d(band.First.X + axis.X * u, band.First.Y + axis.Y * u);
                var radius = band.FirstRadius + (band.LastRadius - band.FirstRadius) * u;
                await Assert.That(nearest.DistanceSquaredTo(contact)).IsLessThanOrEqualTo(radius * radius + 1e-10);
            }
        }
    }

    private static Plane3d Tilted(double degrees, Point3d origin)
    {
        var (sin, cos) = Math.SinCos(double.DegreesToRadians(degrees));
        return new(origin, new(-sin, 0, cos));
    }

    private static double[] Read(Point3d point) => [point.X, point.Y, point.Z];

    private static double[] Read(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static async Task Compare(string key, Func<IReadOnlyList<double>> evaluate)
    {
        IReadOnlyList<double> actual;
        try
        {
            actual = evaluate();
        }
        catch (ArgumentException)
        {
            actual = [-1];
        }
        var reference = await SolidCoreReference.ReadObservations("face_pairs_and_contact_bands", "TEDTOOLKIT_FACE_PAIRS_AND_CONTACT_BANDS_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Count).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-9).Because($"{key}, value {i}");
    }
}
