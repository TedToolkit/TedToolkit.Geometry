// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/twist_volume.rs.

namespace TedToolkit.Geometry;

/// <summary>Rotates the transverse planes of a volume at a constant rate along the frame's Z axis.</summary>
public sealed partial class TwistVolume : VolumeMap3d
{
    private static readonly Vector3d UnitZ = new(0, 0, 1);
    private readonly double _rate;

    /// <summary>Creates a twist in the supplied frame.</summary>
    /// <param name="frame">The origin, starting radial direction, and axis of the twist.</param>
    /// <param name="periodDistance">The signed axial distance for one full turn. Negative values reverse the handedness.</param>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The period is zero, nonfinite, or too small for a finite rate.</exception>
    public TwistVolume(Frame3d frame, double periodDistance) : this(frame, periodDistance, DefaultZoneTolerance) { }

    /// <summary>Creates a twist with an explicit minimum period for geometric validation.</summary>
    /// <param name="frame">The origin, radial reference, and axis of the twist.</param>
    /// <param name="periodDistance">The finite signed distance for one revolution, with a finite rate.</param>
    /// <param name="minimumPeriodDistance">The finite nonnegative magnitude required by <see cref="VolumeMap3d.CheckGeometry"/>.</param>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The period or its minimum is invalid.</exception>
    public TwistVolume(Frame3d frame, double periodDistance, double minimumPeriodDistance) : base(frame)
    {
        if (!(minimumPeriodDistance >= 0 && double.IsFinite(minimumPeriodDistance)))
            throw new ArgumentOutOfRangeException(nameof(minimumPeriodDistance));
        _rate = Math.Tau / periodDistance;
        if (!double.IsFinite(periodDistance) || !double.IsFinite(_rate))
            throw new ArgumentOutOfRangeException(nameof(periodDistance));
        PeriodDistance = periodDistance;
        MinimumPeriodDistance = minimumPeriodDistance;
    }

    /// <summary>Gets the signed axial distance for one revolution.</summary>
    public double PeriodDistance { get; }

    /// <summary>Gets the minimum period magnitude used by geometric validation.</summary>
    public double MinimumPeriodDistance { get; }

    /// <inheritdoc />
    public override Bounds3d ParameterDomain => Bounds3d.Unbounded;

    /// <inheritdoc />
    public override Point3d[] GetInverseParameterGuesses(Point3d point)
    {
        var local = ReadProjectionPoint(point);
        var (sine, cosine) = Math.SinCos(-Angle(local.Z));
        var inverse = Rotate(local, sine, cosine);
        return inverse.IsFinite ? [inverse] : throw new ArithmeticException("The inverse twist exceeds the finite range.");
    }

    private protected override Point3d EvaluateOriented(Point3d parameters, int order, Span<Vector3d> partials)
    {
        var (sine, cosine) = Math.SinCos(Angle(parameters.Z));
        var point = Rotate(parameters, sine, cosine);
        if (order > 0)
        {
            var u = new Vector3d(cosine, sine, 0);
            var v = new Vector3d(-sine, cosine, 0);
            partials[PartialIndex(order, 1, 0, 0)] = u;
            partials[PartialIndex(order, 0, 1, 0)] = v;
            partials[PartialIndex(order, 0, 0, 1)] = new Vector3d(-point.Y, point.X, 0).Scale(_rate).Add(UnitZ);
            if (order >= 2)
            {
                var radial = new Vector3d(point.X, point.Y, 0);
                partials[PartialIndex(order, 1, 0, 1)] = v.Scale(_rate);
                partials[PartialIndex(order, 0, 1, 1)] = u.Scale(-_rate);
                partials[PartialIndex(order, 0, 0, 2)] = radial.Scale(-_rate).Scale(_rate);
                if (order == 3)
                {
                    partials[PartialIndex(order, 1, 0, 2)] = u.Scale(-_rate).Scale(_rate);
                    partials[PartialIndex(order, 0, 1, 2)] = v.Scale(-_rate).Scale(_rate);
                    partials[PartialIndex(order, 0, 0, 3)] = new Vector3d(point.Y, -point.X, 0).Scale(_rate).Scale(_rate).Scale(_rate);
                }
            }
        }
        return OrientEvaluation(point, partials);
    }

    private double Angle(double height)
    {
        var angle = height * _rate;
        return double.IsFinite(angle) ? angle : Math.Tau * ((height % PeriodDistance) / PeriodDistance);
    }

    private static Point3d Rotate(Point3d point, double sine, double cosine) =>
        new(cosine * point.X - sine * point.Y, sine * point.X + cosine * point.Y, point.Z);
}
