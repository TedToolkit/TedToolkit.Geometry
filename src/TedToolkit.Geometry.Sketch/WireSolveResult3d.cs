using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents the fitted geometry and diagnostic state of a spatial wire solve.</summary>
public sealed class WireSolveResult3d
{
    internal WireSolveResult3d(ImmutableArray<Point3d> points, ImmutableArray<CircularArc3d> arcs, ImmutableArray<BSplineCurve> splines,
        ImmutableArray<int> failingConstraints, ImmutableArray<double?> dimensionValues, int degreesOfFreedom, bool succeeded, bool freedomCountComplete,
        int? oversizedCoordinates, int? oversizedRows, bool exceededWorkBudget)
    {
        Points = points;
        Arcs = arcs;
        Splines = splines;
        FailingConstraints = failingConstraints;
        DimensionValues = dimensionValues;
        DegreesOfFreedom = degreesOfFreedom;
        Succeeded = succeeded;
        FreedomCountComplete = freedomCountComplete;
        OversizedCoordinates = oversizedCoordinates;
        OversizedRows = oversizedRows;
        ExceededWorkBudget = exceededWorkBudget;
    }

    /// <summary>Gets the output points in input order. Rejected components retain their input positions.</summary>
    public ImmutableArray<Point3d> Points { get; }

    /// <summary>Gets the exact spatial arcs rebuilt from the returned fit points, in input arc order.</summary>
    public ImmutableArray<CircularArc3d> Arcs { get; }

    /// <summary>Gets the spatial splines rebuilt from the returned points, in input spline order.</summary>
    public ImmutableArray<BSplineCurve> Splines { get; }

    /// <summary>Gets the zero-based indices of failing driving constraints in input order.</summary>
    public ImmutableArray<int> FailingConstraints { get; }

    /// <summary>Gets measured values by input constraint index, with null for non-dimensions or undefined measurements.</summary>
    public ImmutableArray<double?> DimensionValues { get; }

    /// <summary>Gets remaining local degrees of freedom, with uncounted components treated as free.</summary>
    public int DegreesOfFreedom { get; }

    /// <summary>Gets whether all components solved and every wire retained valid geometry.</summary>
    public bool Succeeded { get; }

    /// <summary>Gets whether the freedom count accounts for every component.</summary>
    public bool FreedomCountComplete { get; }

    /// <summary>Gets the number of coordinates in the largest group that exceeded the dense limits, if any.</summary>
    public int? OversizedCoordinates { get; }

    /// <summary>Gets the number of residual rows in the group reported by <see cref="OversizedCoordinates"/>.</summary>
    public int? OversizedRows { get; }

    /// <summary>Gets whether the numerical solve stopped before convergence because the work budget was spent.</summary>
    public bool ExceededWorkBudget { get; }
}
