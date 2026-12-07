using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Binds a planar B-spline control polygon to sketch points.</summary>
/// <param name="Points">The control point indices in spline order. A periodic polygon omits the repeated seam controls.</param>
/// <param name="Degree">The spline degree, from one through nine.</param>
/// <param name="IsPeriodic">Whether to use a cyclic uniform knot vector.</param>
/// <param name="IsFixed">Whether to fix every control point in the solve.</param>
public readonly record struct SketchControlSpline2d(ImmutableArray<int> Points, int Degree, bool IsPeriodic = false,
    bool IsFixed = false)
{
    /// <summary>Gets the expanded clamped knot vector of an open spline. Empty uses uniform interior knots.</summary>
    public ImmutableArray<double> Knots { get; init; }

    /// <summary>Gets the positive weights of an open spline with authored knots. Empty uses unit weights.</summary>
    public ImmutableArray<double> Weights { get; init; }

    internal bool HasSameBinding(SketchControlSpline2d other) => Degree == other.Degree &&
        IsPeriodic == other.IsPeriodic && IsFixed == other.IsFixed && Points.AsSpan().SequenceEqual(other.Points.AsSpan()) &&
        Knots.AsSpan().SequenceEqual(other.Knots.AsSpan()) && Weights.AsSpan().SequenceEqual(other.Weights.AsSpan());
}
