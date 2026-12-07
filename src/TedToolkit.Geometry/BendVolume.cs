// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/bend_volume.rs.

namespace TedToolkit.Geometry;

/// <summary>Wraps the parameter plane around a neutral radius about the frame's Z axis.</summary>
public sealed partial class BendVolume : VolumeMap3d
{
    private readonly double _rate;

    /// <summary>Creates a bend in the supplied frame.</summary>
    /// <param name="frame">The center, radial reference direction, and axis of the bend.</param>
    /// <param name="neutralRadius">The positive radius at which an arc preserves its V distance.</param>
    /// <param name="singularityTolerance">The nonnegative excluded radial distance at the axis.</param>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or singularity tolerance is invalid.</exception>
    public BendVolume(Frame3d frame, double neutralRadius, double singularityTolerance = 1e-5) : base(frame)
    {
        ValidateRadius(neutralRadius, singularityTolerance);
        NeutralRadius = neutralRadius;
        SingularityTolerance = singularityTolerance;
        _rate = 1 / neutralRadius;
    }

    /// <summary>Gets the radius at which V measures arc length.</summary>
    public double NeutralRadius { get; }

    /// <summary>Gets the radius of the exclusion region around the axis.</summary>
    public double SingularityTolerance { get; }

    /// <inheritdoc />
    public override Bounds3d ParameterDomain =>
        new(new(SingularityTolerance, ParameterInterval.Unbounded.Max), new(-Math.PI * NeutralRadius, Math.PI * NeutralRadius),
            ParameterInterval.Unbounded);

    /// <summary>Checks the primary angular period and the radial distance from the axis.</summary>
    /// <param name="parameters">The parameter point in the local frame.</param>
    /// <returns>True for a finite point in the natural bend domain within the boundary roundoff.</returns>
    public override bool ContainsParameters(Point3d parameters) => parameters.IsFinite &&
        parameters.X > SingularityTolerance - EffectiveZero &&
        Math.Abs(parameters.Y / NeutralRadius) <= Math.PI + EffectiveZero * (1 + Math.PI);

    /// <inheritdoc />
    /// <remarks>On the axis a seed with V equal to zero is returned. The two signed copies of the seam are returned together.</remarks>
    public override Point3d[] GetInverseParameterGuesses(Point3d point)
    {
        var local = ReadProjectionPoint(point);
        var radius = double.Hypot(local.X, local.Y);
        var angle = radius == 0 || radius < SingularityTolerance - EffectiveZero ? 0 : Math.Atan2(local.Y, local.X);
        if (!double.IsFinite(radius))
            throw new ArithmeticException("The inverse bend radius exceeds the finite range.");
        var seed = new Point3d(radius, angle * NeutralRadius, local.Z);
        return Math.Abs(Math.Abs(angle) - Math.PI) <= EffectiveZero
            ? [seed, seed with { Y = -seed.Y }]
            : [seed];
    }

    private protected override Point3d EvaluateOriented(Point3d parameters, int order, Span<Vector3d> partials)
    {
        var angle = parameters.Y / NeutralRadius;
        if (!double.IsFinite(angle))
            angle = Math.Tau * ((parameters.Y % (Math.Tau * NeutralRadius)) / (Math.Tau * NeutralRadius));
        var (sine, cosine) = Math.SinCos(angle);
        var radial = new Vector3d(cosine, sine, 0);
        var tangent = new Vector3d(-sine, cosine, 0);
        var x = parameters.X;
        if (order > 0)
        {
            var speed = x / NeutralRadius;
            partials[PartialIndex(order, 1, 0, 0)] = radial;
            partials[PartialIndex(order, 0, 1, 0)] = tangent.Scale(speed);
            partials[PartialIndex(order, 0, 0, 1)] = new(0, 0, 1);
            if (order >= 2)
            {
                partials[PartialIndex(order, 1, 1, 0)] = tangent.Scale(_rate);
                partials[PartialIndex(order, 0, 2, 0)] = radial.Scale(-speed).Scale(_rate);
                if (order == 3)
                {
                    partials[PartialIndex(order, 1, 2, 0)] = radial.Scale(-_rate).Scale(_rate);
                    partials[PartialIndex(order, 0, 3, 0)] = tangent.Scale(-speed).Scale(_rate).Scale(_rate);
                }
            }
        }
        return OrientEvaluation(new(x * cosine, x * sine, parameters.Z), partials);
    }

    internal static void ValidateRadius(double neutralRadius, double singularityTolerance)
    {
        if (!(double.IsFinite(singularityTolerance) && singularityTolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(singularityTolerance));
        if (!(neutralRadius > 0 && neutralRadius >= singularityTolerance &&
              double.IsFinite(Math.PI * neutralRadius) && double.IsFinite(1 / neutralRadius)))
            throw new ArgumentOutOfRangeException(nameof(neutralRadius));
    }
}
