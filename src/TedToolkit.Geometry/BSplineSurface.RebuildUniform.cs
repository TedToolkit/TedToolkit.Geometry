// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sequential least-squares refitting in SolidCore's solidcore-ops/src/surface_cvs.rs and solidcore-kernel/src/nurbs/srf_rebuild.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaximumRebuildSamples = 1 << 20;
    private static readonly Bounds2d UnitRebuildDomain = new(0, 0, 1, 1);

    /// <summary>Rebuilds a clamped polynomial surface in a uniform spline space on the unit square.</summary>
    /// <param name="degreeU">Target U degree, from one through 17.</param>
    /// <param name="degreeV">Target V degree, from one through 17.</param>
    /// <param name="spansU">Positive U span count. Degree plus spans must be between 2 and 4096.</param>
    /// <param name="spansV">Positive V span count. Degree plus spans must be between 2 and 4096.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting, and certification.</param>
    /// <returns>The fitted surface and its whole-domain deviation bound at corresponding normalized UV parameters.</returns>
    /// <remarks>Each axis uses four evenly spaced samples per control plus one, with at most 1,048,576 samples in total.
    /// The certificate also allows at most 1,048,576 patch controls per surface. The tensor least-squares fit holds the ends of each fitted line of samples.</remarks>
    /// <exception cref="ArgumentException">The form, a degree, a span count, or the sample grid is unsupported.</exception>
    /// <exception cref="ArithmeticException">The fit or certificate cannot be computed in double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (BSplineSurface Surface, double DeviationBound) RebuildUniform(int degreeU, int degreeV, int spansU, int spansV,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequirePolynomialDeviationSurface();
        var source = ActiveSurfaceBounds == UnitRebuildDomain ? this : Reparameterize(UnitRebuildDomain);
        var fitted = source.RefitUniform(degreeU, degreeV, spansU, spansV, cancellationToken);
        return (fitted, source.GetCertifiedDeviationBound(fitted, cancellationToken));
    }

    /// <summary>Refits a clamped polynomial patch over its original parameter rectangle.</summary>
    /// <param name="degreeU">U degree from one to 17.</param>
    /// <param name="degreeV">V degree from one to 17.</param>
    /// <param name="spansU">Positive U span count with at most 4096 controls.</param>
    /// <param name="spansV">Positive V span count with at most 4096 controls.</param>
    /// <param name="cancellationToken">Cancels sampling or fitting.</param>
    /// <returns>The fitted patch with interpolated corners and exactly collapsed source sides preserved.</returns>
    /// <remarks>Use <see cref="GetCertifiedDeviationBound"/> to bound the error on the original domain.</remarks>
    /// <exception cref="ArgumentException">The basis or grid is unsupported, or distinct sample sites coincide.</exception>
    /// <exception cref="ArithmeticException">The requested fit cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BSplineSurface RefitUniform(int degreeU, int degreeV, int spansU, int spansV,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequirePolynomialDeviationSurface();
        var nu = RebuildControlCount(degreeU, spansU, nameof(degreeU), nameof(spansU));
        var nv = RebuildControlCount(degreeV, spansV, nameof(degreeV), nameof(spansV));
        RequireRefitSamples(nu, nv);
        var knotsU = UniformRefitKnots(nu, degreeU, DomainU);
        var knotsV = UniformRefitKnots(nv, degreeV, DomainV);
        _ = RequireRefitCertificate(degreeU, degreeV, knotsU, knotsV);
        return FitUniformGrid(degreeU, degreeV, knotsU, knotsV, cancellationToken);
    }

    private static int RequireRefitSamples(int nu, int nv)
    {
        var samples = (4L * nu + 1) * (4L * nv + 1);
        if (samples > MaximumRebuildSamples)
            throw new ArgumentException("The sample grid exceeds 1,048,576 points.");
        return (int)samples;
    }

    private long RequireRefitCertificate(int degreeU, int degreeV, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        var domain = ActiveSurfaceBounds;
        var piecesU = CommonPatchCuts(KnotsU, knotsU, domain.U).Length - 1;
        var piecesV = CommonPatchCuts(KnotsV, knotsV, domain.V).Length - 1;
        var certificateSize = (long)piecesU * piecesV * (Math.Max(DegreeU, degreeU) + 1) * (Math.Max(DegreeV, degreeV) + 1);
        if (certificateSize > MaximumRebuildSamples)
            throw new ArgumentException("The deviation certificate exceeds 1,048,576 patch controls.");
        return certificateSize;
    }

    private BSplineSurface FitUniformGrid(int degreeU, int degreeV, double[] knotsU, double[] knotsV,
        CancellationToken cancellationToken)
    {
        var nu = knotsU.Length - degreeU - 1;
        var nv = knotsV.Length - degreeV - 1;
        var samplesU = 4 * nu + 1;
        var samplesV = 4 * nv + 1;
        var u = UniformRefitKnots(samplesU, 1, DomainU)[1..^1];
        var v = UniformRefitKnots(samplesV, 1, DomainV)[1..^1];
        var columns = new Point3d[samplesU * samplesV];
        for (var i = 0; i < samplesU; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j < samplesV; j++)
                columns[j * samplesU + i] = Evaluate(u[i], v[j]);
        }
        var intermediate = new Point3d[nu * samplesV];
        for (var j = 0; j < samplesV; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var column = BSplineCurve.FitRebuildSamples(columns.AsSpan(j * samplesU, samplesU), u, degreeU, knotsU);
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

        // Test exact equality. Squared distances can round to zero on short, distinct edges.
        RestorePole(true, false);
        RestorePole(true, true);
        RestorePole(false, false);
        RestorePole(false, true);
        cancellationToken.ThrowIfCancellationRequested();
        return new BSplineSurface(degreeU, degreeV, controls, knotsU, knotsV);

        void RestorePole(bool alongU, bool end)
        {
            var count = alongU ? ControlPointCountV : ControlPointCountU;
            var length = alongU ? nv : nu;
            var step = alongU ? 1 : _countV;
            var stride = alongU ? 1 : nv;
            var start = end ? _controlPoints.Length - 1 - (count - 1) * step : 0;
            var target = end ? controls.Length - 1 - (length - 1) * stride : 0;
            var pole = _controlPoints[start];
            for (var i = 1; i < count; i++)
                if (_controlPoints[start + i * step] != pole)
                    return;
            for (var i = 0; i < length; i++)
                controls[target + i * stride] = pole;
        }
    }

    private static double[] UniformRefitKnots(int count, int degree, (double Start, double End) domain)
    {
        var length = domain.End - domain.Start;
        if (!double.IsFinite(length))
            throw new ArgumentException("The refit domain is too long.", nameof(domain));
        var knots = SplineKnots.CreateUniformClamped(count, degree);
        knots.AsSpan(0, degree + 1).Fill(domain.Start);
        knots.AsSpan(count).Fill(domain.End);
        for (var i = degree + 1; i < count; i++)
        {
            var value = domain.Start + length * knots[i];
            if (!(knots[i - 1] < value && value < domain.End))
                throw new ArgumentException("The parameter interval cannot hold distinct refit knots.", nameof(domain));
            knots[i] = value;
        }
        return knots;
    }

    private static int RebuildControlCount(int degree, int spans, string degreeName, string spansName)
    {
        if (degree is < 1 or > MaximumDeviationDegree)
            throw new ArgumentOutOfRangeException(degreeName);
        var count = (long)degree + spans;
        if (spans < 1 || count is < 2 or > 4096)
            throw new ArgumentOutOfRangeException(spansName, "Use positive spans with degree plus spans between 2 and 4096.");
        return (int)count;
    }
}
