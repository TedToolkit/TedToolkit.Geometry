// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepVolumeMomentEnclosureTests
{
    [Test]
    [Arguments("box-x", 1, 0, 0, 0d)]
    [Arguments("box-y", 0, 1, 0, 0d)]
    [Arguments("box-z", 0, 0, 1, 0d)]
    [Arguments("box-xx", 2, 0, 0, 8d)]
    [Arguments("box-yy", 0, 2, 0, 18d)]
    [Arguments("box-zz", 0, 0, 2, 32d)]
    [Arguments("box-xy", 1, 1, 0, 0d)]
    [Arguments("box-xz", 1, 0, 1, 0d)]
    [Arguments("box-yz", 0, 1, 1, 0d)]
    [Arguments("translated-xx", 2, 0, 0, 8d)]
    [Arguments("rotated-xy", 1, 1, 0, -4.8)]
    [Arguments("reversed-xy", 1, 1, 0, 4.8)]
    [Arguments("frustum-z", 0, 0, 1, -Math.PI)]
    [Arguments("frustum-xx", 2, 0, 0, 31 * Math.PI / 10)]
    [Arguments("frustum-zz", 0, 0, 2, 8 * Math.PI / 5)]
    [Arguments("sphere-zz", 0, 0, 2, 128 * Math.PI / 15)]
    public async Task Should_enclose_signed_moments_about_the_body_center(string key, int x, int y, int z, double exact)
    {
        var native = (await ReadMoments())[key];
        var powers = new BrepMomentPowers(x, y, z);
        var body = key switch
        {
            "translated-xx" => TranslatedBox(),
            "rotated-xy" => RotatedBox(),
            "reversed-xy" => BrepVolumeEnclosureTests.ReverseSides(RotatedBox()),
            "sphere-zz" => BrepPrimitives.CreateSphere(Frame3d.Identity, 2),
            _ when key.StartsWith("frustum", StringComparison.Ordinal) => BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 2),
            _ => Box(),
        };
        await Assert.That(body.TryGetVolumeMomentEnclosure(powers, native[0], out var moment)).IsTrue();
        await Assert.That(moment.Origin.X).IsEqualTo(native[1]).Within(1e-6);
        await Assert.That(moment.Origin.Y).IsEqualTo(native[2]).Within(1e-6);
        await Assert.That(moment.Origin.Z).IsEqualTo(native[3]).Within(1e-6);
        await Assert.That(moment.Powers).IsEqualTo(powers);
        await CheckEnclosure(moment, native, exact);
        await Assert.That(native[6]).IsEqualTo(0);
        await Assert.That(moment.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the moment was [{moment.Lower:R}, {moment.Upper:R}] after {moment.Bisections} bisections");
        await Assert.That(moment.Width).IsLessThanOrEqualTo(native[0]);
    }

    [Test]
    [Arguments(1, 0, 0, 120d)]
    [Arguments(2, 0, 0, 608d)]
    [Arguments(1, 1, 0, -420d)]
    public async Task Should_use_the_supplied_origin_for_raw_and_mixed_moments(int x, int y, int z, double exact)
    {
        var body = TranslatedBox();
        await Assert.That(body.TryGetVolumeMomentEnclosure(new(x, y, z), default(Point3d), 1e-6, out var moment)).IsTrue();
        await Assert.That(moment.Origin).IsEqualTo(default(Point3d));
        await Assert.That(moment.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(moment.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(moment.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached);
    }

    [Test]
    public async Task Should_enclose_the_moment_of_a_gapped_cap_and_report_its_weighted_floor()
    {
        var native = (await ReadMoments())["gap-z"];
        var origin = new Point3d(native[1], native[2], native[3]);
        var body = BrepVolumeEnclosureTests.MoveTop(Box(), .02, warp: false);
        var exact = 6 * 4.02 * (2.01 - origin.Z);
        await Assert.That(body.TryGetVolumeMomentEnclosure(new(0, 0, 1), origin, native[0], out var moment)).IsTrue();
        await CheckEnclosure(moment, native, exact);
        await Assert.That(native[6]).IsEqualTo(1);
        await Assert.That(moment.StopReason).IsEqualTo(BrepVolumeEnclosureStop.GapFloor);
        await Assert.That(moment.GapAllowance).IsGreaterThan(0);
        await Assert.That(moment.GapWidthLowerBound).IsGreaterThan(native[0]);
        await Assert.That(moment.GapWidthLowerBound).IsLessThanOrEqualTo(moment.Width);
        await Assert.That(moment.Width - moment.GapWidthLowerBound).IsLessThanOrEqualTo(native[0]);
    }

    [Test]
    public async Task Should_reuse_volume_for_degree_zero_and_reject_invalid_moment_requests()
    {
        var body = Box();
        await Assert.That(body.TryGetVolumeEnclosure(1e-7, out var volume)).IsTrue();
        await Assert.That(body.TryGetVolumeMomentEnclosure(default, 1e-7, out var moment)).IsTrue();
        await Assert.That((moment.Lower, moment.Upper)).IsEqualTo((volume.Enclosure.Lower, volume.Enclosure.Upper));
        await Assert.That(moment.StopReason).IsEqualTo(volume.StopReason);
        await Assert.That(() => body.TryGetVolumeMomentEnclosure(new(-1, 0, 0), 1, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetVolumeMomentEnclosure(new(1, 1, 1), 1, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetVolumeMomentEnclosure(new(1, 0, 0), double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetVolumeMomentEnclosure(new(1, 0, 0), new(double.NaN, 0, 0), 1, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetVolumeMomentEnclosure(new(1, 0, 0), 1, out _, new(canceled: true)))
            .Throws<OperationCanceledException>();
        var sheet = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        await Assert.That(sheet.TryGetVolumeMomentEnclosure(new(1, 0, 0), 1, out _)).IsFalse();
    }

    private static async Task CheckEnclosure(BrepMomentEnclosure moment, double[] native, double exact)
    {
        const double roundoff = 1e-12;
        await Assert.That(native[4]).IsLessThanOrEqualTo(exact + roundoff);
        await Assert.That(native[5]).IsGreaterThanOrEqualTo(exact - roundoff);
        await Assert.That(moment.Lower).IsLessThanOrEqualTo(exact + roundoff);
        await Assert.That(moment.Upper).IsGreaterThanOrEqualTo(exact - roundoff);
        await Assert.That(moment.Lower).IsLessThanOrEqualTo(native[5]);
        await Assert.That(moment.Upper).IsGreaterThanOrEqualTo(native[4]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadMoments() =>
        SolidCoreReference.ReadObservations("volume_moments", "TEDTOOLKIT_VOLUME_MOMENTS_REFERENCE");

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
    private static Brep TranslatedBox() => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, -5, 7)), 2, 3, 4);
    private static Brep RotatedBox() => Box().Transform(new(new(1.6, -.2, 0), new(.6, .8, 0), new(-.8, .6, 0), new(0, 0, 1)));

}
