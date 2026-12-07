using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Binds a planar cubic interpolant to a sequence of sketch points.</summary>
/// <param name="Points">The interpolation point indices. A periodic spline includes the closing point as its last entry.</param>
/// <param name="IsPeriodic">Whether the spline closes with cyclic end conditions.</param>
/// <param name="IsFixed">Whether all interpolation points and tangent handles are fixed.</param>
public readonly record struct SketchFitSpline2d(ImmutableArray<int> Points, bool IsPeriodic = false, bool IsFixed = false)
{
    /// <summary>Gets the optional tangent handle point indices in fit-point order.</summary>
    /// <remarks>A periodic spline has one handle per non-repeated point. The final handle of an open spline points backward.</remarks>
    public ImmutableArray<int> TangentHandles { get; init; }

    internal bool UsesPoint(int point) => Points.Contains(point) ||
        (!TangentHandles.IsDefaultOrEmpty && TangentHandles.Contains(point));

    internal bool HasSameBinding(SketchFitSpline2d other) => IsPeriodic == other.IsPeriodic && IsFixed == other.IsFixed &&
        Points.AsSpan().SequenceEqual(other.Points.AsSpan()) &&
        TangentHandles.AsSpan().SequenceEqual(other.TangentHandles.AsSpan());
}
