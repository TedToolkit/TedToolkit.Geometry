// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic composition and coefficient tests in ssi/src/field.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Classifies a spline cell against an untrimmed analytic support by its implicit coefficients.</summary>
public enum SplineImplicitFieldRelation
{
    /// <summary>The coefficients leave an intersection possible.</summary>
    Unresolved,
    /// <summary>The implicit coefficients vanish within the equation's coincidence threshold.</summary>
    OnSurface,
    /// <summary>All coefficients have the same sign outside the rounding threshold.</summary>
    Separated,
}

/// <summary>An analytic surface equation composed with a Bézier cell in homogeneous coordinates.</summary>
public sealed partial class SplineImplicitField
{
    internal const double RoundingThreshold = 1e-14;
    private readonly bool _hasScale;
    private readonly bool _continuesAfterU;
    private readonly bool _continuesAfterV;
    private readonly double _coefficientScale;
    private readonly SplineFieldSourceProof? _analyticSourceProof;
    private readonly Func<CancellationToken, SplineFieldSourceProof>? _readAnalyticSourceProof;

    internal SplineImplicitField(BernsteinSurfacePolynomial polynomial, Bounds2d domain, bool hasScale,
        bool continuesAfterU, bool continuesAfterV, double coefficientScale = 1,
        SplineFieldSourceProof? analyticSourceProof = null,
        Func<CancellationToken, SplineFieldSourceProof>? readAnalyticSourceProof = null)
    {
        (Polynomial, Domain, _hasScale) = (polynomial, domain, hasScale);
        (_continuesAfterU, _continuesAfterV) = (continuesAfterU, continuesAfterV);
        _coefficientScale = coefficientScale;
        _analyticSourceProof = analyticSourceProof;
        _readAnalyticSourceProof = readAnalyticSourceProof;
    }

    /// <summary>The normalized Bernstein equation over the unit square, composed with the nominal cell.</summary>
    public BernsteinSurfacePolynomial Polynomial { get; }

    /// <summary>The rectangle in the spline's original coordinates corresponding to the unit square.</summary>
    public Bounds2d Domain { get; }

    /// <summary>The relationship indicated by the nominal coefficient hull and, for a prepared analytic field with a source proof, the original-source enclosure.</summary>
    public SplineImplicitFieldRelation Relation
    {
        get
        {
            if (!_hasScale)
                return SplineImplicitFieldRelation.Unresolved;
            var (min, max) = Polynomial.CoefficientBounds;
            var relation = min >= -1e-9 && max <= 1e-9 ? SplineImplicitFieldRelation.OnSurface :
                min > 1e-12 || max < -1e-12 ? SplineImplicitFieldRelation.Separated : SplineImplicitFieldRelation.Unresolved;
            return _analyticSourceProof is { } source && source.Relation != relation
                ? SplineImplicitFieldRelation.Unresolved : relation;
        }
    }
}

public readonly partial record struct SplineIntersectionBezierPiece
{
    /// <summary>Composes an untrimmed analytic surface equation with this Bézier cell.</summary>
    /// <param name="support">A plane, sphere, cylinder, cone or toroidal surface.</param>
    /// <param name="field">The normalized equation in the cell on success.</param>
    /// <returns>True when the surface and the required polynomial degrees are supported and the coefficients are finite.</returns>
    /// <remarks>
    /// The spline must have positive weights. The equation describes both nappes of a cone.
    /// Analytic trims and branch selectors do not affect the equation.
    /// Prepared analytic fields check root coincidence, one-sign shortcuts and empty traces against the original homogeneous source.
    /// An inconclusive source comparison, including the radial proof's work limit, leaves that relationship unresolved.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    public bool TryComposeImplicitField(ISurface3d support, [NotNullWhen(true)] out SplineImplicitField? field)
    {
        ArgumentNullException.ThrowIfNull(support);
        field = null;
        var cell = ReadBezierCell();
        if (!AnalyticImplicitSupport.TryRead(support, out var equation))
            return false;
        var controlProof = ControlProof;
        var points = cell.ControlPoints;
        var weights = cell.Weights;
        var count = points.Length;
        var degreeU = cell.DegreeU;
        var degreeV = cell.DegreeV;
        var (continuesAfterU, continuesAfterV) = (ContinuesAfterU, ContinuesAfterV);
        var limit = BernsteinSurfacePolynomial.MaximumDegree / equation.Degree;
        if (degreeU > limit || degreeV > limit)
            return false;

        var radius = equation.Radius;
        var minor = equation.MinorRadius;
        var lengthScale = Math.Max(radius, minor);
        var origin = equation.Frame.Origin;
        var maximumWeight = weights.IsEmpty ? 1 : 0d;
        for (var i = 0; i < count; i++)
        {
            lengthScale = Math.Max(lengthScale, points[i].OffsetFrom(origin).MaximumMagnitude);
            if (!weights.IsEmpty)
                maximumWeight = Math.Max(maximumWeight, weights[i]);
        }
        if (!double.IsFinite(lengthScale))
            return false;
        if (lengthScale == 0)
        {
            var zero = new BernsteinSurfacePolynomial(degreeU, degreeV, new double[count].AsSpan());
            field = Create(zero, hasScale: false);
            return true;
        }

        var x = new double[count];
        var y = new double[count];
        var z = new double[count];
        var w = new double[count];
        var termScale = radius / lengthScale + minor / lengthScale;
        var (axisX, axisY, axisZ) = (equation.Frame.XAxis, equation.Frame.YAxis, equation.Frame.ZAxis);
        for (var i = 0; i < count; i++)
        {
            var d = points[i].OffsetFrom(origin).Divide(lengthScale);
            w[i] = weights.IsEmpty ? 1 : weights[i] / maximumWeight;
            if (!(w[i] > 0))
                return false;
            x[i] = d.Dot(axisX) * w[i];
            y[i] = d.Dot(axisY) * w[i];
            z[i] = d.Dot(axisZ) * w[i];
            termScale = Math.Max(termScale, Math.Max(Math.Abs(x[i]), Math.Max(Math.Abs(y[i]), Math.Abs(z[i]))));
        }
        if (!(termScale > 0 && double.IsFinite(termScale)))
            return false;
        for (var i = 0; i < count; i++)
        {
            x[i] /= termScale;
            y[i] /= termScale;
            z[i] /= termScale;
        }

        var height = Make(z);
        if (equation.Kind == AnalyticImplicitKind.Plane)
        {
            field = Create(height, hasScale: true);
            return true;
        }
        var radial = Square(Make(x)).Add(Square(Make(y)));
        var radiusNet = WeightedLength(radius);
        var polynomial = equation.Kind switch
        {
            AnalyticImplicitKind.Cylinder => radial.Subtract(Square(radiusNet)),
            AnalyticImplicitKind.Sphere => radial.Add(Square(height)).Subtract(Square(radiusNet)),
            AnalyticImplicitKind.Cone => radial.Subtract(Square(radiusNet.AddScaled(height, equation.Slope))),
            AnalyticImplicitKind.Torus => Torus(),
            _ => throw new InvalidOperationException("Unknown analytic surface equation."),
        };
        field = Create(polynomial, hasScale: true);
        return true;

        SplineImplicitField Create(BernsteinSurfacePolynomial polynomial, bool hasScale)
        {
            SplineFieldSourceProof? analyticSourceProof = null;
            Func<CancellationToken, SplineFieldSourceProof>? readAnalyticSourceProof = null;
            if (controlProof is { } proof)
            {
                if (equation.Kind == AnalyticImplicitKind.Plane)
                    analyticSourceProof = proof.ReadPlaneFieldProof(equation.Frame);
                else if (hasScale)
                {
                    // Compose for the nominal root shortcuts now. For a mixed field,
                    // defer this check until the proposed section or empty result.
                    var (min, max) = polynomial.CoefficientBounds;
                    if (min >= -1e-9 && max <= 1e-9 || min > SplineImplicitField.RoundingThreshold ||
                        max < -SplineImplicitField.RoundingThreshold)
                        analyticSourceProof = proof.ReadRadialFieldProof(equation);
                    else
                        readAnalyticSourceProof = token => proof.ReadRadialFieldProof(equation, token);
                }
            }
            return new(polynomial, cell.ActiveSurfaceBounds, hasScale, continuesAfterU, continuesAfterV,
                analyticSourceProof: analyticSourceProof, readAnalyticSourceProof: readAnalyticSourceProof);
        }

        BernsteinSurfacePolynomial Make(double[] coefficients) => new(degreeU, degreeV, coefficients.AsSpan());

        BernsteinSurfacePolynomial WeightedLength(double length)
        {
            var scale = (length / lengthScale) / termScale;
            var coefficients = new double[count];
            for (var i = 0; i < count; i++)
                coefficients[i] = w[i] * scale;
            return Make(coefficients);
        }

        BernsteinSurfacePolynomial Torus()
        {
            var majorSquared = Square(radiusNet);
            var centerDistance = radial.Add(Square(height)).Add(majorSquared).Subtract(Square(WeightedLength(minor)));
            return Square(centerDistance).AddScaled(majorSquared.Multiply(radial), -4);
        }

        static BernsteinSurfacePolynomial Square(BernsteinSurfacePolynomial polynomial) => polynomial.Multiply(polynomial);
    }
}

internal enum AnalyticImplicitKind { Plane, Cylinder, Cone, Sphere, Torus }

internal readonly record struct AnalyticImplicitSupport(AnalyticImplicitKind Kind, Frame3d Frame, double Radius = 0,
    double MinorRadius = 0, double Angle = 0)
{
    internal int Degree => Kind switch { AnalyticImplicitKind.Plane => 1, AnalyticImplicitKind.Torus => 4, _ => 2 };
    internal double Slope => Math.Tan(Angle);

    internal static bool TryRead(ISurface3d surface, out AnalyticImplicitSupport result)
    {
        switch (surface)
        {
            case PlanarSurface3d plane when TryReadPlaneFrame(plane, out var frame):
                result = new(AnalyticImplicitKind.Plane, frame);
                return true;
            case CylinderSurface3d cylinder:
                result = new(AnalyticImplicitKind.Cylinder, cylinder.Frame, cylinder.Radius);
                return true;
            case ConeSurface3d cone:
                result = new(AnalyticImplicitKind.Cone, cone.Frame, cone.RadiusAtOrigin, Angle: cone.HalfAngleRadians);
                return true;
            case SphereSurface3d sphere:
                result = new(AnalyticImplicitKind.Sphere, sphere.Frame, sphere.Radius);
                return true;
            case TorusSurface3d torus:
                result = new(AnalyticImplicitKind.Torus, torus.Frame, torus.MajorRadius, torus.MinorRadius);
                return true;
            case ToroidalSurface3d toroidal:
                result = new(AnalyticImplicitKind.Torus, toroidal.Frame, Math.Abs(toroidal.MajorRadius), toroidal.MinorRadius);
                return true;
            default:
                result = default;
                return false;
        }
    }

    private static bool TryReadPlaneFrame(PlanarSurface3d plane, out Frame3d frame)
    {
        frame = default;
        return plane.AxisU.TryNormalizeDirection(out var u) && plane.AxisV.TryNormalizeDirection(out var v) &&
            u.Cross(v).TryNormalizeDirection(out var normal) &&
            Frame3d.TryReadOrthonormalAxes(plane.Origin, u, normal.Cross(u), out frame);
    }
}
