// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the volume enclosures in wr_614_coincident_strip_crossing.rs.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ArchivedStripVolumeEnclosureTests
{
    private const double Width = .04;

    [Test]
    [Arguments("body", 47534.0631202, 47534.1021680)]
    [Arguments("kept", 150.8624456, 150.9011549)]
    public async Task The_archived_operand_reaches_the_requested_absolute_volume_width(string shape,
        double nativeLower, double nativeUpper)
    {
        var data = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", $"curved_strip_join_{shape}.smb"));
        var part = LegacyBrepFileReader.Read(data, LegacyDatabaseEncoding.BinaryLittleEndian);
        await Enclose(part, nativeLower, nativeUpper);
    }

    internal static async Task Check(Brep body, Brep kept, Brep union)
    {
        var bodyVolume = await Enclose(body, 47534.0631202, 47534.1021680);
        var keptVolume = await Enclose(kept, 150.8624456, 150.9011549);
        var unionVolume = await Enclose(union, 47684.9444051, 47684.9842170);
        var lowSum = double.BitDecrement(bodyVolume.Lower + keptVolume.Lower);
        var highSum = double.BitIncrement(bodyVolume.Upper + keptVolume.Upper);
        await Assert.That(unionVolume.Lower <= highSum && unionVolume.Upper >= lowSum).IsTrue();
        var lowDifference = double.BitDecrement(unionVolume.Lower - highSum);
        var highDifference = double.BitIncrement(unionVolume.Upper - lowSum);
        await Assert.That(lowDifference >= -3 * Width && highDifference <= 3 * Width).IsTrue();
    }

    private static async Task<BrepVolumeEnclosure> Enclose(Brep part, double nativeLower, double nativeUpper)
    {
        var success = part.TryGetVolumeEnclosure(Width, out var result);
        await Assert.That(success && result.StopReason == BrepVolumeEnclosureStop.Reached).IsTrue()
            .Because($"requested {Width:R}, got {result}");
        await Assert.That(result.Enclosure.Width).IsLessThanOrEqualTo(Width);
        await Assert.That(result.Enclosure.Lower <= nativeUpper && result.Enclosure.Upper >= nativeLower).IsTrue();
        await Assert.That(result.Bisections).IsLessThanOrEqualTo(3 * 4096);
        return result.Enclosure;
    }
}
