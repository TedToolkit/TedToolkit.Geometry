// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmGauss.h and NL_Gauss.h, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents a quadrature sample location and its integration weight.</summary>
/// <param name="Location">The query location.</param>
/// <param name="Weight">The factor multiplying the integrand at <paramref name="Location"/>.</param>
public readonly record struct GaussLegendreNode(double Location, double Weight)
{
    /// <summary>Maps a sample from the canonical interval [−1, 1] to an oriented interval.</summary>
    /// <param name="start">The endpoint corresponding to −1.</param>
    /// <param name="end">The endpoint corresponding to 1.</param>
    /// <returns>The mapped location and the weight scaled by half the signed interval width.</returns>
    public GaussLegendreNode MapTo(double start, double end)
    {
        var halfWidth = (end - start) / 2.0;
        return new(start + halfWidth * (Location + 1.0), halfWidth * Weight);
    }
}

/// <summary>Provides the fixed Gauss–Legendre quadrature rules used by SMLib.</summary>
public static partial class GaussLegendreRule
{
    /// <summary>Gets the largest available node count.</summary>
    public const int MaximumPointCount = 40;

    /// <summary>Gets the highest polynomial degree integrated exactly in exact arithmetic.</summary>
    public const int MaximumPolynomialDegree = 2 * MaximumPointCount - 1;

    /// <summary>Gets the smallest available node count for the requested polynomial degree.</summary>
    /// <param name="polynomialDegree">The required degree of exactness, from zero through 79.</param>
    /// <returns>A node count from 1 through 40.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The degree is outside the supported range.</exception>
    public static int GetPointCount(int polynomialDegree)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(polynomialDegree);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(polynomialDegree, MaximumPolynomialDegree);
        return polynomialDegree / 2 + 1;
    }

    /// <summary>Gets the highest polynomial degree integrated exactly by the rule in exact arithmetic.</summary>
    /// <param name="pointCount">The number of nodes, from 1 through 40.</param>
    /// <returns>The degree of exactness, <c>2 * pointCount - 1</c>.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The node count is outside the supported range.</exception>
    public static int GetPolynomialDegree(int pointCount)
    {
        ValidatePointCount(pointCount);
        return 2 * pointCount - 1;
    }

    /// <summary>Gets the locations and weights for the canonical interval [−1, 1].</summary>
    /// <param name="pointCount">The number of nodes, from 1 through 40.</param>
    /// <returns>The shared read-only rule in increasing location order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The node count is outside the supported range.</exception>
    public static ReadOnlySpan<GaussLegendreNode> GetNodes(int pointCount)
    {
        ValidatePointCount(pointCount);
        return Rules[pointCount];
    }

    private static void ValidatePointCount(int pointCount)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(pointCount, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(pointCount, MaximumPointCount);
    }

    private static GaussLegendreNode[][] ExpandSymmetricRules(GaussLegendreNode[][] rules)
    {
        for (var count = 1; count < rules.Length; count++)
        {
            var nonnegative = rules[count];
            var negativeCount = count / 2;
            var rule = new GaussLegendreNode[count];
            for (var i = 0; i < negativeCount; i++)
            {
                var node = nonnegative[nonnegative.Length - 1 - i];
                rule[i] = new(-node.Location, node.Weight);
            }
            nonnegative.AsSpan().CopyTo(rule.AsSpan(negativeCount));
            rules[count] = rule;
        }
        return rules;
    }
}
