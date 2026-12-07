// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mapped offset sheet and its partials in solidcore/src/surface/offset_definition.rs.

namespace TedToolkit.Geometry;

/// <summary>Maps a spline form's parameters to the unchanged basis of a normal offset.</summary>
/// <param name="Origin">The basis coordinates at the form's parameter origin.</param>
/// <param name="Scale">The nonzero rates along the basis U and V axes.</param>
/// <param name="SwapAxes">Whether the form's V parameter maps to basis U and its U parameter maps to basis V.</param>
public readonly record struct OffsetFaceParameterMap(Point2d Origin, Vector2d Scale, bool SwapAxes = false)
{
    /// <summary>Gets the map that preserves the basis parameters.</summary>
    public static OffsetFaceParameterMap Identity => new(default, new(1, 1));

    /// <summary>Maps a pair of form parameters into the basis chart.</summary>
    public Point2d ToBasis(Point2d parameters) => SwapAxes
        ? new(Origin.X + Scale.X * parameters.Y, Origin.Y + Scale.Y * parameters.X)
        : new(Origin.X + Scale.X * parameters.X, Origin.Y + Scale.Y * parameters.Y);
}

/// <summary>A signed offset of a spline's natural normal, with the chart and deviation bound of its face form.</summary>
/// <remarks>Evaluating the definition gives the offset itself. A B-rep face separately retains its certified spline form.</remarks>
public sealed class OffsetFaceDefinition : ISurface3d, IBrepFaceLabel
{
    /// <summary>Creates an offset definition and the claimed bound to verify when it is attached to a face.</summary>
    /// <exception cref="ArgumentException">The map is nonfinite or singular.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance is zero or nonfinite, or the bound is negative or nonfinite.</exception>
    public OffsetFaceDefinition(BSplineSurface basis, double distance, double formDeviationBound, OffsetFaceParameterMap? parameterMap = null)
    {
        ArgumentNullException.ThrowIfNull(basis);
        if (!double.IsFinite(distance) || distance == 0)
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(double.IsFinite(formDeviationBound) && formDeviationBound >= 0))
            throw new ArgumentOutOfRangeException(nameof(formDeviationBound));
        var map = parameterMap ?? OffsetFaceParameterMap.Identity;
        if (!double.IsFinite(map.Origin.X) || !double.IsFinite(map.Origin.Y) ||
            !double.IsFinite(map.Scale.X) || !double.IsFinite(map.Scale.Y) || map.Scale.X == 0 || map.Scale.Y == 0)
            throw new ArgumentException("The offset requires a finite nonsingular map.", nameof(parameterMap));
        Basis = basis;
        Distance = distance;
        FormDeviationBound = formDeviationBound;
        ParameterMap = map;
    }

    /// <summary>Gets the original spline whose U-by-V normal defines the offset direction.</summary>
    public BSplineSurface Basis { get; }
    /// <summary>Gets the displacement along the basis normal.</summary>
    public double Distance { get; }
    /// <summary>Gets the allowed distance between corresponding points on the definition and the face form.</summary>
    public double FormDeviationBound { get; }
    /// <summary>Gets the map from the face's chart into the basis chart.</summary>
    public OffsetFaceParameterMap ParameterMap { get; }

    /// <summary>Verifies that the bicubic form lies within the stored deviation bound on its full chart.</summary>
    /// <remarks>Each mapped form span must lie in one basis span. The charts can be reversed or swapped.</remarks>
    /// <returns>True when pointwise agreement is proved.</returns>
    public bool CertifyForm(BSplineSurface form, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(form);
        return Basis.CertifyMappedNormalOffset(form, Distance, FormDeviationBound, ParameterMap, cancellationToken);
    }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => EvaluateDerivatives(u, v, 0, 0, []);

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = EvaluateDerivatives(u, v, 1, 1, derivatives);
        return (point, derivatives[1], derivatives[0]);
    }

    /// <summary>Evaluates the exact offset and its rectangular grid of partials up to order three per parameter.</summary>
    /// <param name="u">The form's U parameter.</param>
    /// <param name="v">The form's V parameter.</param>
    /// <param name="maxOrderU">The highest U order, inclusive.</param>
    /// <param name="maxOrderV">The highest V order, inclusive.</param>
    /// <param name="derivatives">The partials in U-major order with V varying fastest and the position omitted.</param>
    /// <returns>The point on the exact offset.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An order or mapped parameter is outside its range.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">The basis normal is undefined or an evaluated quantity is nonfinite.</exception>
    public Point3d EvaluateDerivatives(double u, double v, int maxOrderU, int maxOrderV, Span<Vector3d> derivatives)
    {
        if (maxOrderU is < 0 or > 3)
            throw new ArgumentOutOfRangeException(nameof(maxOrderU));
        if (maxOrderV is < 0 or > 3)
            throw new ArgumentOutOfRangeException(nameof(maxOrderV));
        if (derivatives.Length < (maxOrderU + 1) * (maxOrderV + 1) - 1)
            throw new ArgumentException("The destination must hold all partial derivatives.", nameof(derivatives));
        var swapped = ParameterMap.SwapAxes;
        var p = swapped ? maxOrderV : maxOrderU;
        var q = swapped ? maxOrderU : maxOrderV;
        var s = Basis.SnapOffsetParameter(alongU: true, ParameterMap.Origin.X, ParameterMap.Scale.X, swapped ? v : u);
        var t = Basis.SnapOffsetParameter(alongU: false, ParameterMap.Origin.Y, ParameterMap.Scale.Y, swapped ? u : v);
        var baseStride = q + 2;
        Span<Vector3d> source = stackalloc Vector3d[(p + 2) * baseStride];
        var origin = Basis.EvaluateDerivatives(s, t, p + 1, q + 1, source[1..]);
        Span<Vector3d> offset = stackalloc Vector3d[(p + 1) * (q + 1)];
        ReadOffsetPartials(source, offset, p, q, Distance);
        for (var i = 0; i <= maxOrderU; i++)
        for (var j = i == 0 ? 1 : 0; j <= maxOrderV; j++)
        {
            var (a, b) = swapped ? (j, i) : (i, j);
            var partial = offset[a * (q + 1) + b].Scale(Power(ParameterMap.Scale.X, a) * Power(ParameterMap.Scale.Y, b));
            if (!partial.IsFinite)
                throw new ArithmeticException("The offset partial exceeds the finite range.");
            derivatives[i * (maxOrderV + 1) + j - 1] = partial;
        }
        var point = origin.Along(offset[0], 1);
        return point.IsFinite ? point : throw new ArithmeticException("The offset position exceeds the finite range.");
    }

    private static void ReadOffsetPartials(ReadOnlySpan<Vector3d> source, Span<Vector3d> offset, int p, int q, double distance)
    {
        var stride = q + 1;
        var baseStride = q + 2;
        Span<Vector3d> normals = stackalloc Vector3d[offset.Length];
        Span<double> lengths = stackalloc double[offset.Length];
        Span<Vector3d> unitNormals = stackalloc Vector3d[offset.Length];
        for (var i = 0; i <= p; i++)
        for (var j = 0; j <= q; j++)
        {
            var index = i * stride + j;
            var normal = default(Vector3d);
            for (var a = 0; a <= i; a++)
            for (var b = 0; b <= j; b++)
                normal = normal.Add(source[(a + 1) * baseStride + b].Cross(source[(i - a) * baseStride + j - b + 1])
                    .Scale(Binomial(i, a) * Binomial(j, b)));
            normals[index] = normal;

            // Differentiate L² = N·N before dividing N by L to get the unit-normal partials.
            if (index == 0)
            {
                lengths[0] = normal.Length;
                if (!(lengths[0] > 0 && double.IsFinite(lengths[0])))
                    throw new ArithmeticException("The offset basis has no regular normal at the requested parameters.");
            }
            else
            {
                var length = 0d;
                for (var a = 0; a <= i; a++)
                for (var b = 0; b <= j; b++)
                {
                    var left = a * stride + b;
                    var right = (i - a) * stride + j - b;
                    var lowerLengths = left != 0 && right != 0 ? lengths[left] * lengths[right] : 0;
                    length += Binomial(i, a) * Binomial(j, b) * (normals[left].Dot(normals[right]) - lowerLengths);
                }
                lengths[index] = length / (2 * lengths[0]);
            }
            var numerator = normal;
            for (var a = 0; a <= i; a++)
            for (var b = a == 0 ? 1 : 0; b <= j; b++)
                numerator = numerator.Subtract(unitNormals[(i - a) * stride + j - b]
                    .Scale(Binomial(i, a) * Binomial(j, b) * lengths[a * stride + b]));
            unitNormals[index] = numerator.Divide(lengths[0]);
            offset[index] = index == 0 ? unitNormals[0].Scale(distance) :
                source[i * baseStride + j].Add(unitNormals[index].Scale(distance));
        }
    }

    private static double Power(double value, int exponent) => exponent switch
    {
        0 => 1, 1 => value, 2 => value * value, _ => value * value * value,
    };

    private static int Binomial(int n, int k) => k == 0 || k == n ? 1 : n;
}
