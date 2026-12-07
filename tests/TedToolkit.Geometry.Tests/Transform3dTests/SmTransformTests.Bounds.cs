// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Bounding-box observations for the TestSmTransform differential, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.Transform3dTests;

internal sealed partial class SmTransformTests
{
    private static async Task ObserveBounds(Dictionary<string, double[]> observations)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var identity = Transform3d.Identity;
        var scaled = new Transform3d(new(1, -2, 0.5), new(2, 0, 0), new(0, 3, 0), new Vector3d(0, 0, 4));
        var skewed = new Transform3d(new(5, -2, 1), new(2, 1, 0), new(0, 3, 1), new Vector3d(1, -0.25, 2));
        var singular = new Transform3d(new(1, -2, 3), x, y, new Vector3d());
        var finite = new Bounds3d(1, -3, 0, 5, 4, 2);
        var flat = new Bounds3d(1, -3, 2, 5, 4, 2);
        var unbounded = Bounds3d.Unbounded;
        var halfBounded = new Bounds3d(unbounded.Min.X, -3, 0, 5, unbounded.Max.Y, 2);
        var world = PseudoBox3d.Empty;
        PseudoBox3d.TryCreate(new(0, -1, 0), z, x, Bounds3d.Empty, out var permuted);
        PseudoBox3d.TryCreate(new(1, 1, 0), new(0, 1, 1), new(1, 0, 1),
            new Bounds3d(60, 70, 80, 63, 74, 85), out var oblique);

        var identityBounds = identity.EvaluateBounds(finite);
        var scaledBounds = scaled.EvaluateBounds(finite);
        var obliqueBounds = skewed.EvaluateBounds(finite, oblique);
        var halfOblique = skewed.EvaluateBounds(halfBounded, oblique);

        await Assert.That(identityBounds.AxisAligned).IsEqualTo(finite);
        await Assert.That(identityBounds).IsEqualTo(identity.EvaluateBounds(finite, world));
        var finiteMinimum = scaledBounds.AxisAligned.Min;
        await Assert.That(finiteMinimum).IsEqualTo(new Point3d(2.5, -7, 2));
        await Assert.That(obliqueBounds).IsEqualTo(skewed.EvaluateBounds(finite, oblique.Clear()));
        foreach (var corner in finite.GetCorners())
        {
            var mapped = skewed.Transform(corner);
            await Assert.That(obliqueBounds.AxisAligned.Contains(mapped, 1e-10)).IsTrue();
            await Assert.That(obliqueBounds.Oriented.Contains(mapped, 1e-10)).IsTrue();
        }
        await Assert.That(halfOblique.AxisAligned).IsEqualTo(Bounds3d.Unbounded);
        await Assert.That(halfOblique.Oriented.Basis).IsEqualTo(world.Basis);

        observations.Add("bounds-identity", Bounds(identityBounds));
        observations.Add("bounds-scaled", Bounds(scaledBounds));
        observations.Add("bounds-skewed-aligned-source", Bounds(skewed.EvaluateBounds(finite, world)));
        observations.Add("bounds-signed-permutation", Bounds(scaled.EvaluateBounds(finite, permuted)));
        observations.Add("bounds-oblique", Bounds(obliqueBounds));
        observations.Add("bounds-flat", Bounds(skewed.EvaluateBounds(flat, oblique)));
        observations.Add("bounds-half-aligned", Bounds(scaled.EvaluateBounds(halfBounded)));
        observations.Add("bounds-half-aligned-permuted", Bounds(scaled.EvaluateBounds(halfBounded, permuted)));
        observations.Add("bounds-half-skewed", Bounds(skewed.EvaluateBounds(halfBounded)));
        observations.Add("bounds-half-oblique", Bounds(halfOblique));
        observations.Add("bounds-unbounded-aligned", Bounds(scaled.EvaluateBounds(unbounded)));
        observations.Add("bounds-unbounded-oblique", Bounds(skewed.EvaluateBounds(unbounded, oblique)));
        observations.Add("bounds-initial", Bounds(identity.EvaluateBounds(Bounds3d.Empty)));
        observations.Add("bounds-singular-oblique", Bounds(singular.EvaluateBounds(finite, oblique)));

        var (singularAxisAligned, singularOriented) = singular.EvaluateBounds(finite);
        var singularInterval = singularOriented.GetInterval(2);
        observations.Add("bounds-singular-aligned",
        [
            1, singularAxisAligned.Min.X, singularAxisAligned.Min.Y, singularAxisAligned.Max.X, singularAxisAligned.Max.Y,
            Flag(double.IsNaN(singularAxisAligned.Min.Z)), Flag(double.IsPositiveInfinity(singularAxisAligned.Max.Z)),
            Flag(double.IsNaN(singularInterval.Min)), Flag(double.IsPositiveInfinity(singularInterval.Max)),
            Flag(singularOriented.GetBasis(0) == x), Flag(singularOriented.GetBasis(1) == y), Flag(singularOriented.GetBasis(2) == z),
        ]);
        observations.Add("bounds-aliased", Bounds(obliqueBounds));
        observations.Add("bounds-separate-outputs", Bounds(obliqueBounds));
    }

    private static double[] Bounds((Bounds3d AxisAligned, PseudoBox3d Oriented) result) =>
    [
        1, .. Point(result.AxisAligned.Min), .. Point(result.AxisAligned.Max),
        .. Vector(result.Oriented.GetBasis(0)), .. Vector(result.Oriented.GetBasis(1)), .. Vector(result.Oriented.GetBasis(2)),
        .. Interval(result.Oriented.GetInterval(0)), .. Interval(result.Oriented.GetInterval(1)), .. Interval(result.Oriented.GetInterval(2)),
    ];

    private static double[] Interval(ParameterInterval interval) => [interval.Min, interval.Max];
}
