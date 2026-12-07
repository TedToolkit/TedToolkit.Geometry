// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded STEP inversion in surface/surf_of_revolution/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies a pole or periodic seam at an inverted STEP point.</summary>
public enum RevolutionPointLocation
{
    /// <summary>The point is on the axis of revolution.</summary>
    Pole,
    /// <summary>The point lies on the seam of the sweep.</summary>
    USeam,
    /// <summary>The point lies on the seam of the generating profile.</summary>
    VSeam,
    /// <summary>The point lies on both periodic seams.</summary>
    UvSeam,
    /// <summary>The point is away from poles and periodic seams.</summary>
    Interior,
}

/// <summary>The STEP parameters and location of a point on a surface of revolution.</summary>
/// <param name="Parameters">The unwrapped sweep angle in degrees and the generating profile parameter.</param>
/// <param name="Location">The point's relation to the pole and periodic seams.</param>
public readonly record struct RevolutionStepInversion(Point2d Parameters, RevolutionPointLocation Location);

public sealed partial class SurfaceOfRevolution3d
{
    /// <summary>Finds STEP coordinates that evaluate within the model-space tolerance of the given point.</summary>
    /// <param name="point">The finite model-space point to invert.</param>
    /// <param name="inversion">The parameters and seam or pole classification on success.</param>
    /// <param name="distanceTolerance">The finite positive model-space tolerance.</param>
    /// <param name="parameterHint">An optional finite STEP point that selects the upper copy of a seam.</param>
    /// <returns>Whether the point can be inverted in the active STEP domain.</returns>
    /// <remarks>For a meridian profile the search tests the positive half-plane first. Profiles in a different
    /// plane or with nonplanar controls use the bounded spline point solver. An axial point uses the start of the sweep.</remarks>
    /// <exception cref="ArgumentException">The point or hint is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry exceeds the available precision.</exception>
    public bool TryInvertStepPoint(Point3d point, out RevolutionStepInversion inversion,
        double distanceTolerance = 1e-8, Point2d? parameterHint = null)
    {
        var local = ReadInversionTarget(point, distanceTolerance, out var radialDistance);
        if (parameterHint is { IsFinite: false })
            throw new ArgumentException("The parameter hint must be finite.", nameof(parameterHint));
        inversion = default;
        var sweep = StepDomain.U;
        var span = StepDomain.V;
        var profileClosed = _profile is { } profile
            ? SplineClosure.IsClosed(profile) && span.Min == profile.DomainStart && span.Max == profile.DomainEnd
            : _circularProfile && _firstRadius != 0 && span.IsClosed(360);

        if (_profile is { } generator && !IsMeridian(generator))
        {
            var options = new SurfacePointSearchOptions(SurfacePointQuery.Intersect, distanceTolerance);
            foreach (var candidate in SolveStepPoint(point, options))
            {
                var uv = candidate.Parameters.Min;
                var uSeam = sweep.IsClosed(360) && AtEnd(sweep, uv.X);
                var vSeam = profileClosed && AtEnd(span, uv.Y);
                if (Finish(uv.X, uv.Y, uSeam, vSeam, out inversion))
                    return true;
            }
            return false;
        }

        var effectiveAxis = radialDistance < EffectiveZero * (1 + point.MaximumMagnitude);
        var angle = ReadSweepAngle(local.X, local.Y);
        if (TryReadMeridianParameter(new(radialDistance, 0, local.Z), profileClosed, distanceTolerance, out var v, out var vSeamFound))
            return TryFinishMeridian(angle, v, vSeamFound, out inversion);
        return !effectiveAxis &&
            TryReadMeridianParameter(new(-radialDistance, 0, local.Z), profileClosed, distanceTolerance, out v, out vSeamFound) &&
            TryFinishMeridian(ReadSweepAngle(-local.X, -local.Y), v, vSeamFound, out inversion);

        bool TryFinishMeridian(double longitude, double v, bool vSeam, out RevolutionStepInversion result)
        {
            result = default;
            if (effectiveAxis)
                return Finish(sweep.Min, v, false, vSeam, out result);
            if (!sweep.ContainsPeriodic(longitude, 360, out var match))
                return false;
            var u = sweep.Clamp(match.Value);
            var uSeam = sweep.IsClosed(360) && sweep.IsOnPeriodicBoundary(u, 360, out _,
                distanceTolerance / radialDistance / RadiansPerDegree);
            return Finish(u, v, uSeam, vSeam, out result);
        }

        bool Finish(double u, double v, bool uSeam, bool vSeam, out RevolutionStepInversion result)
        {
            result = default;
            var pole = radialDistance < distanceTolerance;
            if (!pole && uSeam && parameterHint is { } hint && hint.X > sweep.Midpoint)
                u = sweep.Max;
            if (!pole && vSeam)
                v = parameterHint is { } meridianHint && meridianHint.Y > span.Midpoint ? span.Max : span.Min;
            if (EvaluateStep(u, v).OffsetFrom(point).Length > distanceTolerance)
                return false;
            var location = pole ? RevolutionPointLocation.Pole : (uSeam, vSeam) switch
            {
                (true, true) => RevolutionPointLocation.UvSeam,
                (true, false) => RevolutionPointLocation.USeam,
                (false, true) => RevolutionPointLocation.VSeam,
                _ => RevolutionPointLocation.Interior,
            };
            result = new(new(u, v), location);
            return true;
        }

        static bool AtEnd(ParameterInterval interval, double value)
        {
            var snapped = interval.Snap(value);
            return snapped == interval.Min || snapped == interval.Max;
        }
    }

    private bool IsMeridian(BSplineCurve generator)
    {
        foreach (var point in generator.ControlPoints)
            if (Math.Abs(Frame.ToLocal(point).Y) > PointQueryRoundoff * (1 + point.MaximumMagnitude + Frame.Origin.MaximumMagnitude))
                return false;
        return true;
    }

    private bool TryReadMeridianParameter(Point3d local, bool closed, double tolerance, out double v, out bool seam)
    {
        var span = StepDomain.V;
        seam = false;
        if (_profile is { } curve)
        {
            var contacts = curve.SolvePoint(Frame.ToWorld(local), new(CurvePointQuery.Intersect, tolerance), span);
            v = contacts.Length == 0 ? default : contacts[0].Parameters.Min;
            seam = closed && contacts.Length > 1 && span.Snap(v) == span.Min && span.Snap(contacts[^1].Parameters.Max) == span.Max;
            return contacts.Length != 0;
        }

        v = _circularProfile ? Math.Atan2(local.Z, local.X - _firstRadius) / RadiansPerDegree : local.Z;
        if (_circularProfile && _firstRadius != 0)
        {
            span.ContainsPeriodic(v, 360, out var match);
            v = match.Value;
        }
        v = span.Clamp(v);
        Span<Vector3d> section = stackalloc Vector3d[1];
        ReadSection(v, section, SplineKnotSide.Right);
        seam = closed && (v == span.Min || v == span.Max);
        return section[0].AsPoint().OffsetFrom(local).Length <= tolerance;
    }

    private static double ReadSweepAngle(double x, double y)
    {
        var radians = Math.Atan2(y, x);
        if (Math.Abs(radians) < EffectiveZero)
            return 0;
        return (radians < 0 ? radians + Math.Tau : radians) / RadiansPerDegree;
    }
}
