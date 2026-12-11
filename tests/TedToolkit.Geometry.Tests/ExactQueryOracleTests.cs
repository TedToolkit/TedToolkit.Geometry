// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the arithmetic and corpus in solidcore/src/query/exact.rs.

using static TedToolkit.Geometry.FloatingPointExpansion;

namespace TedToolkit.Geometry.Tests;

internal sealed class ExactQueryOracleTests
{
    [Test]
    public async Task Should_keep_the_native_residual_and_exact_cancellation_sign()
    {
        var large = Math.ScaleB(1, 53);
        await Assert.That(AddWithResidual(large, 1)).IsEqualTo((large, 1d));
        await Assert.That(Estimate(Subtract(Add([large], [1]), [large]))).IsEqualTo(1d);
        await Assert.That(Sign(Subtract([large], [large]))).IsEqualTo(0);

        var delta = Math.ScaleB(1, -27);
        var residual = -Math.ScaleB(1, -54);
        if (!TryProduct(1 + delta, 1 - delta, out var product))
            throw new InvalidOperationException("The source oracle product must be exactly representable as an expansion.");
        await Assert.That(Estimate(Subtract(product, [1]))).IsEqualTo(residual);
        await Assert.That(Sign(Subtract(product, [1]))).IsEqualTo(-1);

        var decimalSum = Subtract(Add([.1], [.2]), [.3]);
        await Assert.That(Estimate(decimalSum)).IsEqualTo(Math.ScaleB(1, -55));
        await Assert.That(Sign(decimalSum)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_enclose_exact_squared_distances_on_the_native_binary64_corpus()
    {
        var count = 0;
        var state = 0x726f756e64696e67UL;
        for (var i = 0; i < 4096; i++)
        {
            var scale = (i % 4) switch
            {
                0 => 1,
                1 or 2 => Math.ScaleB(1, 29),
                _ => Math.ScaleB(1, -20),
            };
            var first = new Point3d(Mantissa(ref state) * scale, -Mantissa(ref state) * scale, Mantissa(ref state) * scale);
            var second = (i % 4) switch
            {
                1 => new Point3d(Math.BitIncrement(first.X), Math.BitDecrement(first.Y), Math.BitIncrement(first.Z)),
                2 => new Point3d(first.X + Mantissa(ref state), first.Y + Mantissa(ref state), first.Z - Mantissa(ref state)),
                _ => new Point3d(-Mantissa(ref state) * scale, Mantissa(ref state) * scale, Mantissa(ref state) * scale),
            };
            if (!first.TryGetDistance(second, out var interval))
                throw new InvalidOperationException($"The finite native corpus pair {i} could not be measured.");

            var squared = Add(Add(
                Square(Subtract([first.X], [second.X])),
                Square(Subtract([first.Y], [second.Y]))),
                Square(Subtract([first.Z], [second.Z])));
            var lower = Subtract([interval.Value], [interval.ErrorBound]);
            var upper = Add([interval.Value], [interval.ErrorBound]);
            if (Sign(Subtract(Square(upper), squared)) < 0 ||
                Sign(lower) > 0 && Sign(Subtract(squared, Square(lower))) < 0)
                throw new InvalidOperationException($"The certified error excludes the exact distance of corpus pair {i}.");
            count++;
        }
        await Assert.That(count).IsEqualTo(4096);
    }

    private static double[] Square(double[] expansion)
    {
        double[] squared = [];
        foreach (var component in expansion)
        {
            if (!TryScale(expansion, component, out var scaled))
                throw new InvalidOperationException("The original corpus keeps all expansion products in range.");
            squared = Add(squared, scaled);
        }
        return squared;
    }

    private static double Mantissa(ref ulong state)
    {
        ulong z;
        unchecked
        {
            state += 0x9e3779b97f4a7c15;
            z = state;
            z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9;
            z = (z ^ (z >> 27)) * 0x94d049bb133111eb;
            z ^= z >> 31;
        }
        return BitConverter.Int64BitsToDouble((long)(0x3ff0000000000000 | (z & 0x000fffffffffffff)));
    }
}
