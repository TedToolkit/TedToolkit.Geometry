// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/srf_adv/p3.rs and the pole normal in nurbs/srf_nurb.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A point and oriented unit normal sampled on a surface.</summary>
/// <param name="Point">The evaluated point.</param>
/// <param name="Normal">The unit normal oriented by the U tangent crossed with the V tangent.</param>
public readonly record struct SurfaceGridSample(Point3d Point, Vector3d Normal);

public sealed partial class BSplineSurface
{
    private const int MaximumPointNormalGridSamples = (1 << 30) / (6 * sizeof(double));

    /// <summary>Evaluates points and oriented unit normals on a tensor grid of parameters.</summary>
    /// <param name="parametersU">Nonempty nondecreasing parameters in the closed active U domain.</param>
    /// <param name="parametersV">Nonempty nondecreasing parameters in the closed active V domain.</param>
    /// <param name="samples">The samples in U-major order, with V varying fastest, or null when a normal cannot be evaluated.</param>
    /// <param name="sideU">The span on the chosen side of an interior U knot.</param>
    /// <param name="sideV">The span on the chosen side of an interior V knot.</param>
    /// <param name="cancellationToken">Cancels evaluation of the grid.</param>
    /// <returns>True when every grid point and its oriented normal can be evaluated.</returns>
    /// <remarks>When one partial vanishes at a pole, the mixed derivative supplies the limiting normal.</remarks>
    /// <exception cref="ArgumentException">A sequence is empty, out of domain, or unsorted, or a knot side is invalid.</exception>
    /// <exception cref="ArithmeticException">The grid output exceeds the supported memory budget.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryEvaluatePointNormalGrid(ReadOnlySpan<double> parametersU, ReadOnlySpan<double> parametersV,
        [NotNullWhen(true)] out SurfaceGridSample[]? samples, SplineKnotSide sideU = SplineKnotSide.Right,
        SplineKnotSide sideV = SplineKnotSide.Right, CancellationToken cancellationToken = default)
    {
        ValidateAxis(parametersU, DomainU.Start, DomainU.End, nameof(parametersU));
        ValidateAxis(parametersV, DomainV.Start, DomainV.End, nameof(parametersV));
        ValidateDerivativeLocation(parametersU[0], parametersV[0], sideU, sideV);
        var count = (long)parametersU.Length * parametersV.Length;
        if (count > MaximumPointNormalGridSamples)
            throw new ArithmeticException("The output grid exceeds the supported memory budget.");

        cancellationToken.ThrowIfCancellationRequested();
        var grid = new SurfaceGridSample[(int)count];
        var tolerance = ScaledNumber.From(1e-10);
        samples = null;
        try
        {
            for (var i = 0; i < parametersU.Length; i++)
                for (var j = 0; j < parametersV.Length; j++)
                {
                    if ((j & 255) == 0)
                        cancellationToken.ThrowIfCancellationRequested();
                    var u = parametersU[i];
                    var v = parametersV[j];
                    var point = ReadScaledSurfaceTangents(u, v, sideU, sideV, out var du, out var dv);
                    var a = du.Coordinates;
                    var b = dv.Coordinates;
                    var cross = a.Cross(b);
                    var length = cross.Length;
                    if (length.MagnitudeWithin(tolerance) &&
                        !TryReadGridPoleNormal(u, v, sideU, sideV, a, b, tolerance, out cross, out length))
                        return false;
                    grid[i * parametersV.Length + j] = new(point, cross.Unit(length));
                }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        samples = grid;
        return true;

        static void ValidateAxis(ReadOnlySpan<double> sites, double lower, double upper, string name)
        {
            if (sites.IsEmpty)
                throw new ArgumentException("At least one parameter is required.", name);
            foreach (var site in sites)
            {
                if (!(lower <= site && site <= upper))
                    throw new ArgumentException("The parameters must be nondecreasing and within the active domain.", name);
                lower = site;
            }
        }
    }

    private bool TryReadGridPoleNormal(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV,
        ScaledVector3d a, ScaledVector3d b, ScaledNumber tolerance, out ScaledVector3d cross, out ScaledNumber length)
    {
        var lengthU = a.Length;
        var lengthV = b.Length;
        var shortU = lengthU.MagnitudeWithin(tolerance);
        var shortV = lengthV.MagnitudeWithin(tolerance);
        cross = default;
        length = default;
        if (shortU && shortV)
            return false;

        if (shortU || shortV)
        {
            var (_, mixed, _) = ReadNormalSecondPartials(u, v, sideU, sideV);
            cross = shortU ? mixed.Coordinates.Cross(b) : a.Cross(mixed.Coordinates);
            if (shortU ? v == DomainV.End : u == DomainU.End)
                cross = cross.Scale(ScaledNumber.From(-1));
        }
        else
        {
            var unitA = a.Scale(ScaledNumber.From(1).Divide(lengthU));
            var unitB = b.Scale(ScaledNumber.From(1).Divide(lengthV));
            cross = unitA.Cross(unitB);
        }
        length = cross.Length;
        return !length.MagnitudeWithin(tolerance);
    }
}
