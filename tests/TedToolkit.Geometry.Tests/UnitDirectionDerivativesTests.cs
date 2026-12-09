// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the unitized_derivative2 and unitized_derivative3 cases in geom/vector3d.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class UnitDirectionDerivativesTests
{
    [Test]
    public async Task Should_match_the_native_direction_jet_and_preserve_it_under_uniform_scaling()
    {
        Vector3d[] native = [new(0, 0, 1), default, default];
        Vector3d[] expected = [new(0, 0, 1), new(0, -1, 0), new(0, 0, -3)];
        Vector3d[] result = new Vector3d[3];
        var source = new Vector3d(0, 1, 0);
        for (var order = 1; order <= 3; order++)
        {
            await Assert.That(source.TryGetUnitDirectionDerivatives(native.AsSpan(0, order), result)).IsTrue();
            await Assert.That(result.Take(order).SequenceEqual(expected.Take(order))).IsTrue();
        }

        // At zero, (1+t)(cos t, sin t, 0) has this jet and normalizes to (cos t, sin t, 0).
        var scale = Math.ScaleB(1, 1020);
        Vector3d[] mixed = [new(scale, scale, 0), new(-scale, 2 * scale, 0), new(-3 * scale, -scale, 0)];
        Vector3d[] unit = [new(0, 1, 0), new(-1, 0, 0), new(0, -1, 0)];
        await Assert.That(new Vector3d(scale, 0, 0).TryGetUnitDirectionDerivatives(mixed, mixed)).IsTrue();
        await Assert.That(mixed.SequenceEqual(unit)).IsTrue();

        await Assert.That(default(Vector3d).TryGetUnitDirectionDerivatives(native, result)).IsFalse();
        await Assert.That(result.SequenceEqual(expected)).IsTrue();

        var maximum = double.MaxValue;
        await Assert.That(new Vector3d(maximum, maximum, 0).TryGetUnitDirectionDerivatives([new(0, 0, maximum)], result)).IsTrue();
        await Assert.That(result[0].Z).IsEqualTo(Math.Sqrt(.5)).Within(2e-16);
        await Assert.That(result[1]).IsEqualTo(expected[1]);
    }
}
