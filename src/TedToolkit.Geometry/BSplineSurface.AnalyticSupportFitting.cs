// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the structural, planar and spherical branches of solidcore/src/surface/recognise.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Analytic geometry recognized from a spline's spatial support.</summary>
/// <param name="Support">The recognized surface in its own parameters.</param>
/// <param name="MaximumSampleDeviation">The largest sampled distance for a fitted match, or null for a whole-form certificate.</param>
public sealed record AnalyticSplineSupport(ISurface3d Support, double? MaximumSampleDeviation)
{
    /// <summary>Whether the support was certified over the spline's full parameter domain.</summary>
    public bool IsCertified => MaximumSampleDeviation is null;
}

public sealed partial class BSplineSurface
{
    private const int AnalyticFitGrid = 12;

    /// <summary>Recognizes an analytic support from the surface's spatial geometry.</summary>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for a sampled match.</param>
    /// <param name="recognition">The analytic support and its evidence on success.</param>
    /// <param name="cancellationToken">Cancels the support fitting and sample checks.</param>
    /// <returns>True for a certified support or an analytic candidate that meets the sample tolerance.</returns>
    /// <remarks>The supported exact forms include planes, cylinders, cones, spheres and ring tori.
    /// A sampled match supplies the measured grid deviation. A tolerance of zero requires a whole-form certificate.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRecognizeAnalyticSupport(double tolerance, [NotNullWhen(true)] out AnalyticSplineSupport? recognition,
        CancellationToken cancellationToken = default)
    {
        recognition = null;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();

        try
        {
            var exact = (ISurface3d?)SurfaceParameterCurves.TryReadAffinePatch(this, relativeTolerance: 0) ?? RecognizeAnalyticSupport(0);
            if (exact is not null)
            {
                recognition = new(exact, null);
                return true;
            }
            if (tolerance == 0)
                return false;

            var samples = ReadSupportFitSamples(cancellationToken);
            if (samples.Normals.Count < 6 || !(samples.Bounds.Size.Length is > 0 and < double.PositiveInfinity))
                return false;

            var (position, normal) = samples.Normals[samples.Normals.Count / 2];
            var transverse = Math.Abs(normal.X) < .8 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            if (Frame3d.TryCreateFromStep(position, normal, transverse, out var frame))
            {
                var plane = new PlanarSurface3d(position, frame.XAxis, frame.YAxis);
                if (TryCheckSupportFit(samples.Points, point => Math.Abs(point.OffsetFrom(position).Dot(normal)), tolerance,
                    cancellationToken, out var deviation))
                {
                    recognition = new(plane, deviation);
                    return true;
                }
            }

            if (FitSupportSphere(samples) is { } sphere &&
                TryCheckSupportFit(samples.Points, point => Math.Abs(point.OffsetFrom(sphere.Frame.Origin).Length - sphere.Radius),
                    tolerance, cancellationToken, out var sphereDeviation))
            {
                recognition = new(sphere, LiesOnAnalyticSupport(sphere) ? null : sphereDeviation);
                return true;
            }

            recognition = FitRevolvedSupport(samples, tolerance, cancellationToken);
            return recognition is not null;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private SupportFitSamples ReadSupportFitSamples(CancellationToken cancellationToken)
    {
        var points = new List<Point3d>();
        var candidates = new List<(Point3d Position, Vector3d Normal, double SpeedU, double SpeedV)>();
        var bounds = Bounds3d.Empty;
        var rectangle = ActiveSurfaceBounds;
        var maximumSpeedU = 0d;
        var maximumSpeedV = 0d;
        var relativeFloor = Math.Sqrt(double.BitIncrement(1) - 1);
        for (var i = 0; i <= AnalyticFitGrid; i++)
        for (var j = 0; j <= AnalyticFitGrid; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var u = rectangle.U.Evaluate(i / (double)AnalyticFitGrid);
            var v = rectangle.V.Evaluate(j / (double)AnalyticFitGrid);
            var jet = EvaluateWithDerivatives(u, v, SplineKnotSide.Left, SplineKnotSide.Left);
            points.Add(jet.Point);
            bounds = bounds.Include(jet.Point);
            var speedU = jet.DerivativeU.MaximumMagnitude;
            var speedV = jet.DerivativeV.MaximumMagnitude;
            maximumSpeedU = Math.Max(maximumSpeedU, speedU);
            maximumSpeedV = Math.Max(maximumSpeedV, speedV);
            if (!jet.DerivativeU.TryNormalizeDirection(out var a) || !jet.DerivativeV.TryNormalizeDirection(out var b))
                continue;
            var cross = a.Cross(b);
            if (cross.TryGetLengthAndDirection(out var length, out var normal) && length > relativeFloor)
                candidates.Add((jet.Point, normal, speedU, speedV));
        }
        // At a pole, roundoff in a collapsed tangent can have a well-defined direction.
        // Compare speed with the other samples on the same axis before fitting normal lines.
        var minimumSpeedU = relativeFloor * maximumSpeedU;
        var minimumSpeedV = relativeFloor * maximumSpeedV;
        var normals = candidates.Where(candidate => candidate.SpeedU > minimumSpeedU && candidate.SpeedV > minimumSpeedV)
            .Select(candidate => (candidate.Position, candidate.Normal)).ToList();
        return new(points, normals, bounds);
    }

    private static SphereSurface3d? FitSupportSphere(SupportFitSamples samples)
    {
        var anchor = samples.Bounds.Min.Midpoint(samples.Bounds.Max);
        var scale = samples.Bounds.Size.Length;
        Span<double> matrix = stackalloc double[9];
        Span<double> rhs = stackalloc double[3];
        Span<double> direction = stackalloc double[3];
        Span<double> offset = stackalloc double[3];
        matrix.Clear();
        rhs.Clear();
        foreach (var (position, normal) in samples.Normals)
        {
            var delta = position.OffsetFrom(anchor).Divide(scale);
            direction[0] = normal.X;
            direction[1] = normal.Y;
            direction[2] = normal.Z;
            offset[0] = delta.X;
            offset[1] = delta.Y;
            offset[2] = delta.Z;
            // Each normal contributes the projector I - nnᵀ onto its perpendicular plane.
            for (var row = 0; row < 3; row++)
                for (var column = 0; column < 3; column++)
                {
                    var entry = (row == column ? 1d : 0d) - direction[row] * direction[column];
                    matrix[row * 3 + column] += entry;
                    rhs[row] += entry * offset[column];
                }
        }
        if (!new DenseMatrix(3, 3, matrix).TryInvert(out var inverse))
            return null;
        var b = new Vector3d(rhs[0], rhs[1], rhs[2]);
        double SolveRow(int row) => new Vector3d(inverse[row, 0], inverse[row, 1], inverse[row, 2]).Dot(b);
        var center = anchor.Along(new(SolveRow(0), SolveRow(1), SolveRow(2)), scale);
        if (!center.IsFinite)
            return null;
        var radius = samples.Points.Sum(point => point.OffsetFrom(center).Length / samples.Points.Count);
        return radius > 0 && double.IsFinite(radius)
            ? new(Frame3d.Identity.Translate(center.OffsetFrom(default)), radius)
            : null;
    }

    private bool TryCheckSupportFit(List<Point3d> samples, Func<Point3d, double> distance, double tolerance,
        CancellationToken cancellationToken, out double maximum)
    {
        maximum = 0;
        foreach (var point in samples)
        {
            var gap = distance(point);
            if (!(gap <= tolerance))
                return false;
            maximum = Math.Max(maximum, gap);
        }

        var uSteps = Math.Max(AnalyticFitGrid, 4L * ControlPointCountU);
        var vSteps = Math.Max(AnalyticFitGrid, 4L * ControlPointCountV);
        var domain = ActiveSurfaceBounds;
        for (var i = 0L; i <= uSteps; i++)
        for (var j = 0L; j <= vSteps; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var gap = distance(Evaluate(domain.U.Evaluate(i / (double)uSteps), domain.V.Evaluate(j / (double)vSteps)));
            if (!(gap <= tolerance))
                return false;
            maximum = Math.Max(maximum, gap);
        }
        return true;
    }

    private readonly record struct SupportFitSamples(List<Point3d> Points, List<(Point3d Position, Vector3d Normal)> Normals,
        Bounds3d Bounds);
}
