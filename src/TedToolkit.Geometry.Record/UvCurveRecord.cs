using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents a pair of planar coordinates.</summary>
public readonly record struct Coordinate2(double X, double Y)
{
    internal bool IsFinite => double.IsFinite(X) && double.IsFinite(Y);
}

/// <summary>Represents two homogeneous numerator coordinates and a signed weight.</summary>
public readonly record struct HomogeneousCoordinate2(Coordinate2 Numerator, double Weight)
{
    internal bool IsFinite => Numerator.IsFinite && double.IsFinite(Weight);
}

/// <summary>Represents a curve in a face's two-dimensional parameter chart.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SplineCurve2dRecord), "uvSpline")]
[JsonDerivedType(typeof(HomogeneousSplineCurve2dRecord), "uvHomogeneousSpline")]
public abstract record UvCurveRecord : CurveRecord
{
    /// <summary>Gets the active interval in the curve's authored parameters.</summary>
    /// <returns>The interval from the degree-indexed knot to the control-count-indexed knot.</returns>
    /// <exception cref="ArgumentException">The curve data is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve kind has no knot interval.</exception>
    public TrimIntervalRecord GetParameterDomain()
    {
        ValidateStructure();
        return KnotDomain ?? throw new NotSupportedException("This UV curve kind has no knot interval.");
    }

    internal TrimIntervalRecord? KnotDomain => this switch
    {
        SplineCurve2dRecord spline => BrepRecord.KnotDomain(spline.Knots, spline.Degree),
        HomogeneousSplineCurve2dRecord spline => BrepRecord.KnotDomain(spline.Knots, spline.Degree),
        _ => null,
    };

    /// <summary>Validates the planar control values, degree, and expanded knots.</summary>
    /// <exception cref="ArgumentException">The data is invalid.</exception>
    public abstract override void ValidateStructure();
}

/// <summary>Represents a polynomial UV spline with expanded knots and planar controls.</summary>
public sealed record SplineCurve2dRecord(int Degree, ImmutableArray<Coordinate2> Controls, ImmutableArray<double> Knots)
    : UvCurveRecord
{
    /// <inheritdoc/>
    public override void ValidateStructure() =>
        BrepRecord.Require(!Controls.IsDefault && BrepRecord.AxisCount(Degree, Knots, minimumDegree: 0) == Controls.Length &&
            Controls.All(point => point.IsFinite), "Invalid polynomial UV spline controls.");
}

/// <summary>Represents a UV spline with finite homogeneous numerators and signed or zero weights.</summary>
public sealed record HomogeneousSplineCurve2dRecord(int Degree, ImmutableArray<HomogeneousCoordinate2> Controls,
    ImmutableArray<double> Knots) : UvCurveRecord
{
    /// <inheritdoc/>
    public override void ValidateStructure() =>
        BrepRecord.Require(!Controls.IsDefault && BrepRecord.AxisCount(Degree, Knots, minimumDegree: 0) == Controls.Length &&
            Controls.All(point => point.IsFinite), "Invalid homogeneous UV spline controls.");
}
