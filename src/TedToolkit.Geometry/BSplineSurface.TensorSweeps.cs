// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateSwungSrf and N_CreateTransSweepSrf in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Creates a swung surface from a radial profile and a planar trajectory.</summary>
    /// <param name="profile">The U curve. Its X coordinate gives the signed radius and its Z coordinate gives the height.</param>
    /// <param name="trajectory">The V curve. Its X and Y coordinates give the scaled planar direction.</param>
    /// <param name="scale">The finite factor applied to the horizontal coordinates. Zero collapses them onto the Z axis.</param>
    /// <returns>A surface with the two curves' degrees, knot vectors, and active domains.</returns>
    /// <remarks>
    /// The surface at (u, v) is (scale × profile.X(u) × trajectory.X(v),
    /// scale × profile.X(u) × trajectory.Y(v), profile.Z(u)).
    /// The surface is rational if either curve has weights, with one product weight per control pair.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentException">A curve has a full interior knot break, or the control net is too large.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The scale is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A product control coordinate or weight cannot be represented.</exception>
    public static BSplineSurface CreateSwung(BSplineCurve profile, BSplineCurve trajectory, double scale = 1)
    {
        if (!double.IsFinite(scale))
            throw new ArgumentOutOfRangeException(nameof(scale));
        var factor = ScaledNumber.From(scale);
        return CreateTensorSweep(profile, trajectory, (section, path) =>
        {
            var radius = factor.Multiply(ScaledNumber.From(section.X));
            return new(radius.Multiply(ScaledNumber.From(path.X)).ToDouble(),
                radius.Multiply(ScaledNumber.From(path.Y)).ToDouble(), section.Z);
        });
    }

    /// <summary>Creates the exact sum of a spline profile and a spline trajectory as a tensor-product surface.</summary>
    /// <param name="profile">The U-directed curve.</param>
    /// <param name="trajectory">The V-directed curve. Its position supplies the translation, including its starting offset.</param>
    /// <returns>A surface with the two curves' degrees, knot vectors, and active domains.</returns>
    /// <remarks>The surface is rational if either curve has weights, with one product weight per control pair.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentException">A curve has a full interior knot break, or the control net is too large.</exception>
    /// <exception cref="ArithmeticException">A sum of control coordinates or product of weights cannot be represented.</exception>
    public static BSplineSurface CreateTranslationalSweep(BSplineCurve profile, BSplineCurve trajectory) =>
        CreateTensorSweep(profile, trajectory,
            static (section, path) => new(section.X + path.X, section.Y + path.Y, section.Z + path.Z));

    private static BSplineSurface CreateTensorSweep(BSplineCurve profile, BSplineCurve trajectory,
        Func<Point3d, Point3d, Point3d> combine)
    {
        ArgumentNullException.ThrowIfNull(profile);
        ArgumentNullException.ThrowIfNull(trajectory);
        var countU = profile.ControlPoints.Length;
        var countV = trajectory.ControlPoints.Length;
        if ((long)countU * countV > Array.MaxLength)
            throw new ArgumentException("The sweep control net exceeds the supported array size.");
        var points = new Point3d[countU * countV];
        var weights = profile.Weights.IsEmpty && trajectory.Weights.IsEmpty ? [] : new double[points.Length];
        for (var i = 0; i < countU; i++)
        {
            var section = profile.ControlPoints[i];
            var profileWeight = profile.Weights.IsEmpty ? 1d : profile.Weights[i];
            for (var j = 0; j < countV; j++)
            {
                var path = trajectory.ControlPoints[j];
                var index = i * countV + j;
                points[index] = combine(section, path);
                if (!points[index].IsFinite)
                    throw new ArithmeticException("A sweep control exceeds the finite coordinate range.");
                if (weights.Length != 0)
                {
                    var weight = profileWeight * (trajectory.Weights.IsEmpty ? 1d : trajectory.Weights[j]);
                    if (!(weight > 0 && double.IsFinite(weight)))
                        throw new ArithmeticException("A sweep weight exceeds the positive finite range.");
                    weights[index] = weight;
                }
            }
        }
        return CreateUnclamped(profile.Degree, trajectory.Degree, points, profile.Knots, trajectory.Knots, weights);
    }
}
