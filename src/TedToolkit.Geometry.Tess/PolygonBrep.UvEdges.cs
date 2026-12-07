// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts edge_is_degenerate_with_owner in query/poly.rs.

namespace TedToolkit.Geometry.Tess;

public sealed partial class PolygonBrep
{
    /// <summary>Tests degeneracy after evaluating a UV edge on its support surface.</summary>
    /// <param name="edgeUse">The directed edge-use index. Its endpoints store U and V in X and Y, with Z equal to zero.</param>
    /// <param name="support">The surface evaluated in the same parameter coordinates as the edge.</param>
    /// <param name="naturalDomain">The support's natural UV bounds, used to recognize opposite boundaries and poles.</param>
    /// <param name="tolerance">An explicit finite nonnegative model-space tolerance. The default uses the edge and vertex tolerances.</param>
    /// <param name="parameterTolerance">The finite positive tolerance in the supplied UV units for testing domain boundaries and seams.</param>
    /// <remarks>For a seam candidate with coincident endpoints, the native algorithm also compares a midpoint.
    /// It evaluates the midpoint on the surface when the edge follows a parameter boundary and uses its UV coordinates otherwise.</remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge-use index, domain, or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">An endpoint has a nonzero Z coordinate.</exception>
    /// <exception cref="ArithmeticException">The surface produced a nonfinite point.</exception>
    public bool IsUvEdgeUseDegenerate(int edgeUse, ISurface3d support, Bounds2d naturalDomain, double? tolerance = null,
        double parameterTolerance = 1.2e-8)
    {
        ArgumentNullException.ThrowIfNull(support);
        if (!naturalDomain.IsValid)
            throw new ArgumentOutOfRangeException(nameof(naturalDomain));
        if (!(parameterTolerance > 0 && double.IsFinite(parameterTolerance)))
            throw new ArgumentOutOfRangeException(nameof(parameterTolerance));
        var threshold = GetEdgeUseIntersectionTolerance(edgeUse, tolerance);
        var use = EdgeUses[edgeUse];
        var start = Vertices[use.StartVertex];
        var end = Vertices[use.EndVertex];
        if (start.Z != 0 || end.Z != 0)
            throw new ArgumentException("UV polygon vertices must have zero Z coordinates.", nameof(edgeUse));

        var liftedStart = Evaluate(start);
        var liftedEnd = Evaluate(end);
        if (!AreWithinTolerance(liftedStart, liftedEnd, threshold))
            return false;

        var startU = naturalDomain.U.Classify(start.X, parameterTolerance);
        var startV = naturalDomain.V.Classify(start.Y, parameterTolerance);
        var endU = naturalDomain.U.Classify(end.X, parameterTolerance);
        var endV = naturalDomain.V.Classify(end.Y, parameterTolerance);
        var crossesSeam = Opposite(startU, endU) && Math.Abs(start.Y - end.Y) < parameterTolerance ||
            Opposite(startV, endV) && Math.Abs(start.X - end.X) < parameterTolerance;
        if (!crossesSeam)
            return true;

        var followsBoundary = startU != IntervalPointLocation.Outside && startV != IntervalPointLocation.Outside &&
            (startU == endU && IsEndpoint(startU) || startV == endV && IsEndpoint(startV));
        var midpoint = new Point3d(.5 * start.X + .5 * end.X, .5 * start.Y + .5 * end.Y, 0);
        return AreWithinTolerance(liftedStart, followsBoundary ? Evaluate(midpoint) : midpoint, threshold);

        Point3d Evaluate(Point3d uv)
        {
            var result = support.Evaluate(uv.X, uv.Y);
            return result.IsFinite ? result : throw new ArithmeticException("A polygon edge lift produced a nonfinite point.");
        }

        static bool IsEndpoint(IntervalPointLocation location) =>
            location is IntervalPointLocation.Start or IntervalPointLocation.End;

        static bool Opposite(IntervalPointLocation first, IntervalPointLocation second) =>
            first != second && IsEndpoint(first) && IsEndpoint(second);
    }

    private ScaledNumber GetEdgeUseIntersectionTolerance(int edgeUse, double? tolerance)
    {
        RequireIndex(edgeUse, EdgeUses.Length, nameof(edgeUse));
        if (tolerance is { } value)
        {
            if (!(value >= 0 && double.IsFinite(value)))
                throw new ArgumentOutOfRangeException(nameof(tolerance));
            return ScaledNumber.From(value);
        }

        var use = EdgeUses[edgeUse];
        var edgeTolerance = ScaledNumber.From(EdgeUseTolerances[edgeUse]).Multiply(ScaledNumber.From(2));
        var vertexTolerance = ScaledNumber.From(VertexTolerances[use.StartVertex]).Add(ScaledNumber.From(VertexTolerances[use.EndVertex]));
        return edgeTolerance.MagnitudeWithin(vertexTolerance) ? vertexTolerance : edgeTolerance;
    }

    private static bool AreWithinTolerance(Point3d first, Point3d second, ScaledNumber threshold)
    {
        var start = ScaledVector3d.From(first.OffsetFrom(default));
        var end = ScaledVector3d.From(second.OffsetFrom(default));
        return end.Subtract(start).Length.MagnitudeWithin(threshold);
    }
}
