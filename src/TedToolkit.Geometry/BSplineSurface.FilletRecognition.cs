// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface and radius tests in blend/identify_fillet.rs.

namespace TedToolkit.Geometry;

/// <summary>Specifies which measure stays constant at the sampled ribs of a fillet surface.</summary>
public enum FilletSurfaceLaw
{
    /// <summary>The ribs have a common nonzero circular radius.</summary>
    ConstantRadius,
    /// <summary>The rib chords have a common length.</summary>
    ConstantChord,
    /// <summary>The sampled radius and chord both vary, or are unresolved.</summary>
    Variable,
}

/// <summary>A fillet candidate identified by its isoparametric ribs.</summary>
/// <param name="Section">The shared shape of the sampled ribs.</param>
/// <param name="Law">The sampled constant or variable fillet measure.</param>
/// <param name="NormalPointsOutward">Whether the surface normal at the first rib points away from the rib's curvature.</param>
/// <param name="ConstantRadius">The common radius when present.</param>
/// <param name="ConstantChordLength">The common chord length when present.</param>
/// <param name="EstimatedRadiusRange">The range sampled at rail separation extrema, when requested for a varying radius.</param>
public readonly record struct FilletSurfaceRecognition(FilletSectionKind Section, FilletSurfaceLaw Law, bool NormalPointsOutward,
    double? ConstantRadius, double? ConstantChordLength, ParameterInterval? EstimatedRadiusRange);

/// <summary>A fillet radius estimate from two boundary normals at corresponding rail parameters.</summary>
/// <param name="Radius">The inferred radius.</param>
/// <param name="HasCommonCenter">Whether the extrapolated normals agree at that radius within tolerance.</param>
public readonly record struct FilletRadiusEstimate(double Radius, bool HasCommonCenter);

public sealed partial class BSplineSurface
{
    /// <summary>Tests the surface as a potential fillet by inspecting its ribs along one rail direction.</summary>
    /// <param name="railAxis">The parameter held fixed to extract each rib.</param>
    /// <param name="tolerance">The finite positive rib recognition tolerance in model units.</param>
    /// <param name="includeRadiusRange">Whether to estimate the radius range when the radius is variable or unknown.</param>
    /// <param name="cancellationToken">Cancels sampling and radius-range searches.</param>
    /// <returns>The recognition data, or null if the sampled ribs disagree or cannot be classified.</returns>
    /// <remarks>Tests the endpoints and each distinct interior knot. This samples the support's geometry and
    /// does not inspect trimmed face rails or adjacent faces.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The surface or a required evaluation is unrepresentable.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public FilletSurfaceRecognition? RecognizeFillet(SurfaceParameterAxis railAxis, double tolerance = Brep.DefaultTolerance,
        bool includeRadiusRange = false, CancellationToken cancellationToken = default)
    {
        ValidateFilletAxis(railAxis);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var fixedU = railAxis == SurfaceParameterAxis.U;
        var bounds = ActiveSurfaceBounds;
        var interval = fixedU ? bounds.U : bounds.V;
        var knots = fixedU ? KnotsU : KnotsV;
        cancellationToken.ThrowIfCancellationRequested();
        var first = Rib(interval.Min);
        var initial = first.RecognizeFilletSection(tolerance, cancellationToken);
        if (initial.Kind is not { } kind)
            return null;

        var chord = initial.ChordLength.GetValueOrDefault();
        var radius = initial.CircleRadius.GetValueOrDefault();
        var hasChord = true;
        var hasRadius = radius != 0;
        if (!Matches(interval.Max))
            return null;
        var previous = interval.Min;
        foreach (var knot in knots)
        {
            if (!(knot > previous && knot < interval.Max))
                continue;
            previous = knot;
            if (!Matches(knot))
                return null;
        }

        var origin = bounds.Min;
        var (_, du, dv) = EvaluateWithDerivatives(origin.X, origin.Y, SplineKnotSide.Left, SplineKnotSide.Left);
        var interior = first.EvaluateJet(first.DomainStart).SecondDerivative;
        var outward = du.Cross(dv).Dot(interior) < 0;
        var law = hasRadius ? FilletSurfaceLaw.ConstantRadius : hasChord ? FilletSurfaceLaw.ConstantChord : FilletSurfaceLaw.Variable;
        var range = includeRadiusRange && !hasRadius ? EstimateFilletRadiusRange(railAxis, cancellationToken) : (ParameterInterval?)null;
        return new(kind, law, outward, hasRadius ? radius : null, hasChord ? chord : null, range);

        BSplineCurve Rib(double t) => fixedU ? CreateIsoCurveAtU(t) : CreateIsoCurveAtV(t);

        bool Matches(double t)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var compared = Rib(t).RecognizeFilletSection(tolerance, cancellationToken);
            if (compared.Kind != kind)
                return false;
            hasChord &= Math.Abs(chord - compared.ChordLength.GetValueOrDefault()) <= tolerance;
            hasRadius &= Math.Abs(radius - compared.CircleRadius.GetValueOrDefault()) <= tolerance;
            return true;
        }
    }

    /// <summary>Estimates a radius from the endpoints and boundary normals of one isoparametric rib.</summary>
    /// <param name="railAxis">The parameter held fixed across the rib.</param>
    /// <param name="parameter">The fixed parameter in the active domain.</param>
    /// <param name="centerTolerance">The finite positive model-space tolerance for the common center test.</param>
    /// <returns>The radius and whether the two endpoints name the same center.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis, parameter, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required unit surface normal is undefined.</exception>
    public FilletRadiusEstimate EstimateFilletRadius(SurfaceParameterAxis railAxis, double parameter, double centerTolerance = 1e-6)
    {
        ValidateFilletAxis(railAxis);
        if (!(centerTolerance > 0 && double.IsFinite(centerTolerance)))
            throw new ArgumentOutOfRangeException(nameof(centerTolerance));
        var bounds = ActiveSurfaceBounds;
        var fixedU = railAxis == SurfaceParameterAxis.U;
        if (!double.IsFinite(parameter) || !(fixedU ? bounds.U : bounds.V).Contains(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var (a, au, av) = fixedU ? EvaluateWithDerivatives(parameter, bounds.Min.Y) : EvaluateWithDerivatives(bounds.Min.X, parameter);
        var (b, bu, bv) = fixedU ? EvaluateWithDerivatives(parameter, bounds.Max.Y, SplineKnotSide.Right, SplineKnotSide.Left) :
            EvaluateWithDerivatives(bounds.Max.X, parameter, SplineKnotSide.Left, SplineKnotSide.Right);
        var chord = b.OffsetFrom(a);
        var length = chord.Length;
        if (length < Line3d.EffectiveZero)
            return new(0, true);
        if (!TryUnitNormal(au, av, out var first) || !TryUnitNormal(bu, bv, out var last) || !double.IsFinite(length))
            throw new ArithmeticException("The fillet rib does not have finite endpoints and unit normals.");
        var dot = first.Dot(last);
        var radius = dot >= 1 ? length : length / Math.Sqrt(2 * (1 - dot));
        if (!double.IsFinite(radius))
            throw new ArithmeticException("The estimated radius exceeds double precision.");
        var offset = first.Subtract(last).Scale(radius);
        var gap = chord.Subtract(offset).Length;
        if (gap >= radius)
            gap = chord.Add(offset).Length;
        return new(radius, gap < centerTolerance);

        static bool TryUnitNormal(Vector3d u, Vector3d v, out Vector3d normal)
        {
            normal = default;
            return u.TryNormalizeDirection(out var a) && v.TryNormalizeDirection(out var b) && a.Cross(b).TryNormalizeDirection(out normal);
        }
    }

    private ParameterInterval EstimateFilletRadiusRange(SurfaceParameterAxis railAxis, CancellationToken cancellationToken)
    {
        var bounds = ActiveSurfaceBounds;
        var alongU = railAxis == SurfaceParameterAxis.U;
        var interval = alongU ? bounds.U : bounds.V;
        var first = alongU ? CreateIsoCurveAtV(bounds.Min.Y) : CreateIsoCurveAtU(bounds.Min.X);
        var second = alongU ? CreateIsoCurveAtV(bounds.Max.Y) : CreateIsoCurveAtU(bounds.Max.X);
        var min = EstimateFilletRadius(railAxis, interval.Min).Radius;
        var max = min;
        Include(interval.Max);
        var solver = new LocalSolver1d(Sample);
        var previousParameter = interval.Min;
        if (!Sample(previousParameter, true, out var previous))
            throw new ArithmeticException("The rail separation cannot be evaluated in double precision.");
        for (var step = 1; step <= 30; step++)
        {
            var parameter = interval.Evaluate(step / 30d);
            if (!Sample(parameter, true, out var current))
                throw new ArithmeticException("The rail separation cannot be evaluated in double precision.");
            if (current.IsAccepted)
                Include(parameter);
            else if (previous.Value * current.Value < -Line3d.EffectiveZero)
            {
                var guess = previousParameter - previous.Value * (parameter - previousParameter) / (current.Value - previous.Value);
                var solved = solver.Solve(guess, Line3d.EffectiveZero, interval);
                if (solved.HasSolution)
                    Include(solved.Parameter);
            }
            previousParameter = parameter;
            previous = current;
        }
        return new(min, max);

        bool Sample(double parameter, bool signalErrors, out LocalFunctionSample sample)
        {
            cancellationToken.ThrowIfCancellationRequested();
            const SplineKnotSide side = SplineKnotSide.Left;
            var a = first.EvaluateJet(parameter, side);
            var b = second.EvaluateJet(parameter, side);
            var difference = a.Position.OffsetFrom(b.Position);
            var firstDerivative = a.FirstDerivative.Subtract(b.FirstDerivative);
            var secondDerivative = a.SecondDerivative.Subtract(b.SecondDerivative);
            var value = difference.Dot(firstDerivative);
            var derivative = firstDerivative.Dot(firstDerivative) + difference.Dot(secondDerivative);
            sample = new(value, derivative, Math.Abs(value) <= Line3d.EffectiveZero);
            return double.IsFinite(value) && double.IsFinite(derivative);
        }

        void Include(double parameter)
        {
            var radius = EstimateFilletRadius(railAxis, parameter).Radius;
            min = Math.Min(min, radius);
            max = Math.Max(max, radius);
        }
    }

    private static void ValidateFilletAxis(SurfaceParameterAxis railAxis)
    {
        if (railAxis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(railAxis));
    }
}
