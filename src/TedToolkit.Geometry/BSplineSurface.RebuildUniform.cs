// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sequential least-squares refitting in SolidCore's solidcore-ops/src/surface_cvs.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaximumRebuildSamples = 1 << 20;
    private static readonly Bounds2d UnitRebuildDomain = new(0, 0, 1, 1);

    /// <summary>Rebuilds a clamped polynomial surface in a uniform spline space on the unit square.</summary>
    /// <param name="degreeU">Target U degree, from one through 17.</param>
    /// <param name="degreeV">Target V degree, from one through 17.</param>
    /// <param name="spansU">Positive U span count. Degree plus spans must be between 3 and 4096.</param>
    /// <param name="spansV">Positive V span count. Degree plus spans must be between 3 and 4096.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting, and certification.</param>
    /// <returns>The fitted surface and its whole-domain deviation bound at corresponding normalized UV parameters.</returns>
    /// <remarks>Each axis uses four evenly spaced samples per control plus one, with at most 1,048,576 samples in total.
    /// The tensor least-squares fit holds the ends of each fitted line of samples.</remarks>
    /// <exception cref="ArgumentException">The form, a degree, a span count, or the sample grid is unsupported.</exception>
    /// <exception cref="ArithmeticException">The fit or certificate cannot be computed in double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (BSplineSurface Surface, double DeviationBound) RebuildUniform(int degreeU, int degreeV, int spansU, int spansV,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequirePolynomialDeviationSurface();
        var nu = RebuildControlCount(degreeU, spansU, nameof(degreeU), nameof(spansU));
        var nv = RebuildControlCount(degreeV, spansV, nameof(degreeV), nameof(spansV));
        var samplesU = 4 * nu + 1;
        var samplesV = 4 * nv + 1;
        if ((long)samplesU * samplesV > MaximumRebuildSamples)
            throw new ArgumentException("The sample grid exceeds 1,048,576 points.");

        var source = ActiveSurfaceBounds == UnitRebuildDomain ? this : Reparameterize(UnitRebuildDomain);
        var u = RebuildParameters(samplesU);
        var v = RebuildParameters(samplesV);
        var knotsU = SplineKnots.CreateUniformClamped(nu, degreeU);
        var knotsV = SplineKnots.CreateUniformClamped(nv, degreeV);
        var intermediate = new Point3d[nu * samplesV];
        var samples = new Point3d[samplesU];
        for (var j = 0; j < samplesV; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < samplesU; i++)
                samples[i] = source.EvaluateCore(u[i], v[j], false, SplineKnotSide.Left, SplineKnotSide.Left).Point;
            var column = BSplineCurve.FitRebuildSamples(samples, u, degreeU, knotsU);
            for (var i = 0; i < nu; i++)
                intermediate[i * samplesV + j] = column.ControlPoints[i];
        }

        var controls = new Point3d[nu * nv];
        for (var i = 0; i < nu; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var row = BSplineCurve.FitRebuildSamples(intermediate.AsSpan(i * samplesV, samplesV), v, degreeV, knotsV);
            row.ControlPoints.CopyTo(controls.AsSpan(i * nv, nv));
        }
        var fitted = new BSplineSurface(degreeU, degreeV, controls, knotsU, knotsV);
        return (fitted, source.GetCertifiedDeviationBound(fitted, cancellationToken));
    }

    private static int RebuildControlCount(int degree, int spans, string degreeName, string spansName)
    {
        if (degree is < 1 or > MaximumDeviationDegree)
            throw new ArgumentOutOfRangeException(degreeName);
        var count = (long)degree + spans;
        if (spans < 1 || count is < 3 or > 4096)
            throw new ArgumentOutOfRangeException(spansName, "Use positive spans with degree plus spans between 3 and 4096.");
        return (int)count;
    }

    private static double[] RebuildParameters(int count)
    {
        var parameters = new double[count];
        for (var i = 1; i < count; i++)
            parameters[i] = i / (count - 1d);
        return parameters;
    }
}
