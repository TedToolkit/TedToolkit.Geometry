// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/unbend_volume.rs.

namespace TedToolkit.Geometry;

/// <summary>Unwraps transverse Cartesian coordinates into radius and neutral-radius arc length.</summary>
public sealed partial class UnbendVolume : VolumeMap3d
{
    /// <summary>Creates an unbend in the supplied frame.</summary>
    /// <param name="frame">The center, zero-angle radial direction, and axis of the unbend.</param>
    /// <param name="neutralRadius">The positive radius used to convert angle to arc length.</param>
    /// <param name="singularityTolerance">The nonnegative tolerance for the axis and branch cut.</param>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or singularity tolerance is invalid.</exception>
    public UnbendVolume(Frame3d frame, double neutralRadius, double singularityTolerance = 1e-5) : base(frame)
    {
        BendVolume.ValidateRadius(neutralRadius, singularityTolerance);
        NeutralRadius = neutralRadius;
        SingularityTolerance = singularityTolerance;
    }

    /// <summary>Gets the radius used to convert angle to arc length.</summary>
    public double NeutralRadius { get; }

    /// <summary>Gets the tolerance used to identify the axis and branch cut.</summary>
    public double SingularityTolerance { get; }

    /// <inheritdoc />
    public override Bounds3d ParameterDomain => Bounds3d.Unbounded;

    /// <summary>Classifies a local parameter point against the axis and the negative-U branch cut.</summary>
    /// <param name="parameters">A finite local parameter point.</param>
    /// <param name="tolerance">A nonnegative tolerance. The larger of this and the map's singularity tolerance is used.</param>
    /// <returns>Whether the point lies near either boundary in the transverse plane.</returns>
    /// <exception cref="ArgumentException">The parameters are nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public (bool OnAxis, bool OnSeam) GetParameterBoundary(Point3d parameters, double tolerance = 0)
    {
        if (!parameters.IsFinite)
            throw new ArgumentException("The parameters must be finite.", nameof(parameters));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        tolerance = Math.Max(tolerance, SingularityTolerance);
        return (double.Hypot(parameters.X, parameters.Y) <= tolerance,
            parameters.X < tolerance && Math.Abs(parameters.Y) <= tolerance);
    }

    /// <summary>Tests a parameter-space segment against the cut and the radial singularity.</summary>
    /// <param name="segment">The segment in the volume's local input coordinates.</param>
    /// <returns>True if the segment passes both domain checks. A degenerate segment is tested as a point.</returns>
    /// <remarks>The branch cut test uses the segment. The radial test uses its supporting line, as in SolidCore.</remarks>
    public bool ContainsParameterSegment(LineSegment3d segment)
    {
        var (start, end) = segment;
        var direction = end.OffsetFrom(start);
        if (!start.IsFinite || !end.IsFinite || !direction.IsFinite)
            return false;
        if (direction.Length <= EffectiveZero)
            return true;

        var tolerance = SingularityTolerance;
        if (!OnCutBoundary(start) && !OnCutBoundary(end) && start.Y != 0 && end.Y != 0 &&
            Math.Sign(start.Y) != Math.Sign(end.Y))
        {
            var t = -start.Y / direction.Y;
            if (Math.FusedMultiplyAdd(t, direction.X, start.X) < tolerance - EffectiveZero)
                return false;
        }

        var axis = new Line3d(default, new(0, 0, 1));
        var line = new Line3d(start, direction);
        if (!axis.TryGetClosestParameters(line, out var parameters))
            return double.Hypot(start.X, start.Y) > tolerance;

        var point = line.Evaluate(parameters.SecondParameter);
        return point.IsFinite && double.Hypot(point.X, point.Y) > Math.Abs(tolerance - EffectiveZero);

        bool OnCutBoundary(Point3d point) => point.X <= tolerance && Math.Abs(point.Y - tolerance) <= EffectiveZero;
    }

    /// <inheritdoc />
    public override Point3d[] GetInverseParameterGuesses(Point3d point)
    {
        var local = ReadProjectionPoint(point);
        var (sine, cosine) = Math.SinCos(local.Y / NeutralRadius);
        var inverse = new Point3d(local.X * cosine, local.X * sine, local.Z);
        return inverse.IsFinite ? [inverse] : throw new ArithmeticException("The inverse unbend exceeds the finite range.");
    }

    private protected override Point3d EvaluateOriented(Point3d parameters, int order, Span<Vector3d> partials)
    {
        var (x, y, w) = parameters;
        var radius = double.Hypot(x, y);
        if (order > 0)
        {
            if (!(radius > 0))
                throw new ArithmeticException("The unbend has no partial derivatives at its axis.");
            var c = x / radius;
            var s = y / radius;
            var angleRate = NeutralRadius / radius;
            partials[PartialIndex(order, 1, 0, 0)] = new(c, -s * angleRate, 0);
            partials[PartialIndex(order, 0, 1, 0)] = new(s, c * angleRate, 0);
            partials[PartialIndex(order, 0, 0, 1)] = new(0, 0, 1);
            if (order >= 2)
            {
                var cc = c * c;
                var ss = s * s;
                var cs = c * s;
                partials[PartialIndex(order, 2, 0, 0)] = Second(ss, 2 * cs);
                partials[PartialIndex(order, 1, 1, 0)] = Second(-cs, ss - cc);
                partials[PartialIndex(order, 0, 2, 0)] = Second(cc, -2 * cs);
                if (order == 3)
                {
                    partials[PartialIndex(order, 3, 0, 0)] = Third(-3 * c * ss, 2 * s * (1 - 4 * cc));
                    partials[PartialIndex(order, 2, 1, 0)] = Third(s * (3 * cc - 1), 2 * c * (1 - 4 * ss));
                    partials[PartialIndex(order, 1, 2, 0)] = Third(c * (3 * ss - 1), -2 * s * (1 - 4 * cc));
                    partials[PartialIndex(order, 0, 3, 0)] = Third(-3 * s * cc, -2 * c * (1 - 4 * ss));
                }
            }

            Vector3d Second(double radial, double angular) => new(radial / radius, angular * angleRate / radius, 0);
            Vector3d Third(double radial, double angular) => Second(radial, angular).Divide(radius);
        }
        return OrientEvaluation(new(radius, NeutralRadius * Math.Atan2(y, x), w), partials);
    }
}
