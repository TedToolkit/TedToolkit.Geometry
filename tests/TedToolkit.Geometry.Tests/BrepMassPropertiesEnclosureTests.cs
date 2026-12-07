// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepMassPropertiesEnclosureTests
{
    [Test]
    [Arguments("box")]
    [Arguments("translated")]
    [Arguments("rotated")]
    [Arguments("frustum")]
    public async Task Should_enclose_the_centroid_and_world_inertia_like_pinned_solidcore(string key)
    {
        var native = (await SolidCoreReference.ReadObservations("mass_enclosure", "TEDTOOLKIT_MASS_ENCLOSURE_REFERENCE"))[key];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var body = key switch
        {
            "translated" => box.Translate(new(4, -5, 7)),
            "rotated" => box.Transform(new(new(1.6, -.2, 0), new(.6, .8, 0), new(-.8, .6, 0), new(0, 0, 1))),
            "frustum" => BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 2),
            _ => box,
        };
        await Assert.That(body.TryGetMassPropertiesEnclosure(native[0], out var mass)).IsTrue();
        await Assert.That(mass.MomentCenter.X).IsEqualTo(native[2]).Within(1e-6);
        await Assert.That(mass.MomentCenter.Y).IsEqualTo(native[3]).Within(1e-6);
        await Assert.That(mass.MomentCenter.Z).IsEqualTo(native[4]).Within(1e-6);
        double[] expected = key switch
        {
            "translated" => [52, 24, 5, -3.5, 9, 2288, 2584, 920, -756, 1080, -420],
            "rotated" => [52, 24, 1, 1.5, 2, 193.6, 166.4, 104, 72, 48, 31.2],
            "frustum" => [Math.PI * (5 + 3 * Math.Sqrt(5)), 14 * Math.PI / 3, 0, 0, 11d / 14,
                221 * Math.PI / 30, 221 * Math.PI / 30, 31 * Math.PI / 5, 0, 0, 0],
            _ => [52, 24, 1, 1.5, 2, 200, 160, 104, 72, 48, 36],
        };
        await CheckMass(mass, native, expected, key);
        await Assert.That(mass.FirstUnreached.HasValue).IsEqualTo(native[1] != 0);
    }

    [Test]
    public async Task Should_report_the_first_unreached_width_and_keep_the_gapped_mass_properties()
    {
        var native = (await SolidCoreReference.ReadObservations("mass_enclosure", "TEDTOOLKIT_MASS_ENCLOSURE_REFERENCE"))["gapped"];
        var body = BrepVolumeEnclosureTests.MoveTop(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4), .02, warp: false);
        // Its shorter projection axis gives the managed certificate a smaller gap allowance.
        await Assert.That(body.TryGetMassPropertiesEnclosure(.004, out var mass)).IsTrue();
        await CheckMass(mass, native, EnlargedBoxValues(), "gapped");
        await Assert.That(native[1]).IsEqualTo(1);
        var limit = mass.FirstUnreached.GetValueOrDefault();
        await Assert.That(limit.MomentPowers).IsEqualTo(default(BrepMomentPowers));
        await Assert.That(limit.StopReason).IsEqualTo(BrepVolumeEnclosureStop.GapFloor);
    }

    private static async Task CheckMass(BrepMassPropertiesEnclosure mass, double[] native, double[] expected, string key)
    {
        var measured = new (double Lower, double Upper)[11];
        measured[0] = (mass.SurfaceArea.Lower, mass.SurfaceArea.Upper);
        measured[1] = (mass.Volume.Lower, mass.Volume.Upper);
        ReadBox(mass.Centroid, measured, 2);
        ReadBox(mass.MomentsOfInertia, measured, 5);
        ReadBox(mass.ProductsOfInertia, measured, 8);
        for (var i = 0; i < measured.Length; i++)
        {
            var (lo, hi) = measured[i];
            var nativeLo = native[5 + 2 * i];
            var nativeHi = native[6 + 2 * i];
            const double roundoff = 1e-9;
            await Assert.That(lo).IsLessThanOrEqualTo(expected[i] + roundoff).Because($"component {i} of {key}");
            await Assert.That(hi).IsGreaterThanOrEqualTo(expected[i] - roundoff).Because($"component {i} of {key}");
            await Assert.That(nativeLo).IsLessThanOrEqualTo(expected[i] + roundoff);
            await Assert.That(nativeHi).IsGreaterThanOrEqualTo(expected[i] - roundoff);
            await Assert.That(lo).IsLessThanOrEqualTo(nativeHi);
            await Assert.That(hi).IsGreaterThanOrEqualTo(nativeLo);
        }
    }

    [Test]
    public async Task Should_require_a_positive_manifold_and_a_valid_relative_width()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(() => box.TryGetMassPropertiesEnclosure(0, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.TryGetMassPropertiesEnclosure(double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.TryGetMassPropertiesEnclosure(1e-5, out _, new(canceled: true))).Throws<OperationCanceledException>();
        var sheet = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        await Assert.That(sheet.TryGetMassPropertiesEnclosure(1e-5, out _)).IsFalse();
        var reversed = BrepVolumeEnclosureTests.ReverseSides(box);
        await Assert.That(reversed.TryGetMassPropertiesEnclosure(1e-5, out _)).IsFalse();
    }

    [Test]
    public async Task Should_enclose_world_inertia_after_a_large_translation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1e7, -2e7, 3e7)), 2, 3, 4);
        await Assert.That(body.TryGetMassPropertiesEnclosure(1e-6, out var mass)).IsTrue();
        var center = new Point3d(1e7 + 1, -2e7 + 1.5, 3e7 + 2);
        var expectedInertiaX = 50 + 24 * (center.Y * center.Y + center.Z * center.Z);
        var expectedProductXY = 24 * center.X * center.Y;
        await Assert.That(mass.Centroid.Contains(center)).IsTrue();
        await Assert.That(mass.MomentsOfInertia.Min.X).IsLessThanOrEqualTo(expectedInertiaX);
        await Assert.That(mass.MomentsOfInertia.Max.X).IsGreaterThanOrEqualTo(expectedInertiaX);
        await Assert.That(mass.ProductsOfInertia.Min.Z).IsLessThanOrEqualTo(expectedProductXY);
        await Assert.That(mass.ProductsOfInertia.Max.Z).IsGreaterThanOrEqualTo(expectedProductXY);
        await Assert.That(mass.FirstUnreached).IsNull();
    }

    private static void ReadBox(Bounds3d bounds, (double Lower, double Upper)[] values, int start)
    {
        values[start] = (bounds.Min.X, bounds.Max.X);
        values[start + 1] = (bounds.Min.Y, bounds.Max.Y);
        values[start + 2] = (bounds.Min.Z, bounds.Max.Z);
    }

    private static double[] EnlargedBoxValues()
    {
        const double height = 4.02;
        const double volume = 6 * height;
        const double xx = volume * 4 / 3;
        const double yy = volume * 3;
        const double zz = volume * height * height / 3;
        return [52, volume, 1, 1.5, height / 2, yy + zz, xx + zz, xx + yy,
            volume * 1.5 * height / 2, volume * height / 2, volume * 1.5];
    }
}
