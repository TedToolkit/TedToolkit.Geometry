// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/blend/edge_support.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents the portion of a rolling ball's pipe supported by a sharp edge.</summary>
/// <remarks>The support point lies on the spine. Its normal is the corresponding outward normal of
/// the pipe, with the limit from inside the fan at a fold.</remarks>
public sealed class SharpEdgeRoundSupport
{
    private readonly Frame3d _frame;
    private readonly double _majorRadius;

    internal SharpEdgeRoundSupport(Frame3d frame, double radius, double majorRadius, Bounds2d domain, SurfaceParameterAxis fanParameter)
    {
        _frame = frame;
        _majorRadius = majorRadius;
        Domain = domain;
        FanParameter = fanParameter;
        ReopeningOffset = radius;
        Pipe = fanParameter == SurfaceParameterAxis.U
            ? new CylinderSurface3d(frame, radius)
            : radius < majorRadius ? new TorusSurface3d(frame, majorRadius, radius) : new ToroidalSurface3d(frame, majorRadius, radius);
    }

    /// <summary>Gets the cylindrical or toroidal pipe evaluated in <see cref="Domain"/>.</summary>
    public ISurface3d Pipe { get; }

    /// <summary>Gets the closed pipe chart over which the edge supports a rolling ball.</summary>
    /// <value>For a line, U is the fan angle in radians and V is the distance from the interval's first point.
    /// For a circle, U is the full sweep in radians and V is the tube angle in radians.</value>
    public Bounds2d Domain { get; }

    /// <summary>Gets the chart axis that runs across the fan between the supports.</summary>
    public SurfaceParameterAxis FanParameter { get; }

    /// <summary>Gets the signed model-space offset from the support along its normal that restores the pipe.</summary>
    public double ReopeningOffset { get; }

    /// <summary>Evaluates the collapsed support point and the normal inherited from the pipe.</summary>
    /// <param name="u">The finite first parameter within <see cref="Domain"/>.</param>
    /// <param name="v">The finite second parameter within <see cref="Domain"/>.</param>
    /// <returns>The point on the original spine and its outward normal at this location in the fan.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside the domain or nonfinite.</exception>
    /// <exception cref="ArithmeticException">The support point or its normal cannot be evaluated.</exception>
    public (Point3d Point, Vector3d Normal) Evaluate(double u, double v)
    {
        if (!Domain.U.Contains(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!Domain.V.Contains(v))
            throw new ArgumentOutOfRangeException(nameof(v));

        var (sinU, cosU) = Math.SinCos(u);
        var radial = _frame.XAxis.Scale(cosU).Add(_frame.YAxis.Scale(sinU));
        var tangent = _frame.YAxis.Scale(cosU).Subtract(_frame.XAxis.Scale(sinU));
        var axial = _frame.XAxis.Cross(_frame.YAxis);
        var point = _frame.Origin.Along(axial, v);
        var tubeTangent = axial;
        if (FanParameter == SurfaceParameterAxis.V)
        {
            point = _frame.Origin.Along(radial, _majorRadius);
            var (sinV, cosV) = Math.SinCos(v);
            tubeTangent = axial.Scale(cosV).Subtract(radial.Scale(sinV));
        }

        // Removing the torus's vanishing U scale gives the outward tangent-plane limit at the fold.
        if (!point.IsFinite || !tangent.Cross(tubeTangent).TryNormalizeDirection(out var normal))
            throw new ArithmeticException("The sharp-edge support point or normal cannot be evaluated.");
        return (point, normal);
    }
}

public static partial class ExactRoundBuilder
{
    /// <summary>Creates a rolling-ball support over the smaller fan between two outward normals on an analytic edge.</summary>
    /// <param name="spine">An analytic line, line segment, circle, or circular arc.</param>
    /// <param name="interval">The finite active range in the spine's own parameter.</param>
    /// <param name="firstNormal">The first outward unit normal at <paramref name="at"/>.</param>
    /// <param name="secondNormal">The second outward unit normal at <paramref name="at"/>.</param>
    /// <param name="at">The parameter in <paramref name="interval"/> where the normals are supplied.</param>
    /// <param name="radius">The finite ball radius in model units, greater than 1e-12.</param>
    /// <param name="support">The support when built, or <see langword="null"/> on refusal.</param>
    /// <returns>True for one regular fan with positive angular span. A circular fan ends at its first axial fold
    /// whenever clipping leaves one connected part.</returns>
    /// <remarks>The line uses the two interval endpoints. A circle uses the complete circular spine
    /// and reads the normals in the tube plane at <paramref name="at"/>. Its input frame must agree with an
    /// orthonormal frame within rounding error.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="spine"/> is null.</exception>
    public static bool TryCreateSharpEdgeRoundSupport(ICurve3d spine, ParameterInterval interval,
        Vector3d firstNormal, Vector3d secondNormal, double at, double radius,
        [NotNullWhen(true)] out SharpEdgeRoundSupport? support)
    {
        ArgumentNullException.ThrowIfNull(spine);
        support = null;
        if (spine is not (Circle3d or CircularArc3d or Line3d or LineSegment3d) ||
            !(radius > Line3d.EffectiveZero && double.IsFinite(radius)) ||
            !(interval.Length > 0 && double.IsFinite(interval.Length) && interval.Contains(at)) ||
            interval.Min < spine.DomainStart || interval.Max > spine.DomainEnd ||
            !(Math.Abs(firstNormal.LengthSquared - 1) < Line3d.EffectiveZero &&
              Math.Abs(secondNormal.LengthSquared - 1) < Line3d.EffectiveZero))
            return false;

        support = spine switch
        {
            Circle3d circle => CreateSharpCircleSupport(circle, at, firstNormal, secondNormal, radius),
            CircularArc3d arc => CreateSharpCircleSupport(arc.Circle, at, firstNormal, secondNormal, radius),
            Line3d or LineSegment3d => CreateSharpLineSupport(spine.Evaluate(interval.Min), spine.Evaluate(interval.Max),
                firstNormal, secondNormal, radius),
            _ => null,
        };
        return support is not null;
    }

    private static SharpEdgeRoundSupport? CreateSharpLineSupport(Point3d start, Point3d end, Vector3d firstNormal,
        Vector3d secondNormal, double radius)
    {
        if (!start.IsFinite || !end.IsFinite || !end.OffsetFrom(start).TryGetLengthAndDirection(out var length, out var axis) ||
            !(length >= Line3d.EffectiveZero && double.IsFinite(length)))
            return null;

        if (!axis.Cross(firstNormal).Cross(axis).TryUnitize(out var first) ||
            !axis.Cross(secondNormal).Cross(axis).TryUnitize(out var second))
            return null;
        var sweep = Math.Atan2(first.Cross(second).Dot(axis), first.Dot(second));
        if (!(Math.Abs(sweep) > 0 && Math.Abs(sweep) < Math.PI))
            return null;

        var x = sweep > 0 ? first : second;
        if (!Frame3d.TryCreateOrthonormal(start, x, axis.Cross(x), out var frame))
            return null;
        return new(frame, radius, 0, new(0, 0, Math.Abs(sweep), length), SurfaceParameterAxis.U);
    }

    private static SharpEdgeRoundSupport? CreateSharpCircleSupport(Circle3d circle, double at, Vector3d firstNormal,
        Vector3d secondNormal, double radius)
    {
        var authored = circle.Frame;
        var major = circle.Radius;
        if (!(major > Line3d.EffectiveZero && double.IsFinite(major + radius)) ||
            !Frame3d.TryCreateOrthonormal(authored.Origin, authored.XAxis, authored.YAxis, out var frame))
            return null;

        // The bounds sum the two axis changes and enclose the authored circle's displacement, relative to its radius.
        var xChange = (new RoundedVector3d(authored.XAxis) - new RoundedVector3d(frame.XAxis)).ScaledLength();
        var yChange = (new RoundedVector3d(authored.YAxis) - new RoundedVector3d(frame.YAxis)).ScaledLength();
        if (!((xChange + yChange).High <= CertifiedGeometry.Gamma(32)))
            return null;

        var (sin, cos) = Math.SinCos(at);
        var radial = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
        var axial = frame.ZAxis;
        var (r0, z0) = (firstNormal.Dot(radial), firstNormal.Dot(axial));
        var (r1, z1) = (secondNormal.Dot(radial), secondNormal.Dot(axial));
        var sweep = Math.Atan2(r0 * z1 - z0 * r1, r0 * r1 + z0 * z1);
        if (!(Math.Abs(sweep) > 0 && Math.Abs(sweep) < Math.PI))
            return null;

        var first = Math.Atan2(z0, r0);
        var lo = sweep > 0 ? first : first + sweep;
        if (lo <= -Math.PI)
            lo += Math.Tau;
        var hi = lo + Math.Abs(sweep);
        if (radius > major)
        {
            // Only chart angles with nonnegative distance from the sweep axis survive the fold.
            var fold = Math.Acos(-major / radius);
            var firstLo = Math.Max(lo, -fold);
            var firstHi = Math.Min(hi, fold);
            var secondLo = Math.Max(lo, Math.Tau - fold);
            var secondHi = Math.Min(hi, Math.Tau + fold);
            var firstPart = firstLo <= firstHi;
            var secondPart = secondLo <= secondHi;
            if (firstPart == secondPart)
                return null;
            (lo, hi) = firstPart ? (firstLo, firstHi) : (secondLo, secondHi);
        }

        return lo < hi ? new(frame, radius, major, new(0, lo, Math.Tau, hi), SurfaceParameterAxis.V) : null;
    }
}
