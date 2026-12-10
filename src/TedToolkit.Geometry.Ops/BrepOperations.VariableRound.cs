// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the checked fillet_variable and fillet_variable_ordered paths in solidcore-ops/src/blend.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private const int RoundBandStationIntervals = 32;

    /// <summary>Rounds a straight edge using a spline radius law, starting at the selected vertex.</summary>
    /// <param name="body">The closed body containing the edge.</param>
    /// <param name="edge">The guiding edge ID in the record.</param>
    /// <param name="start">The endpoint at which the radius law starts.</param>
    /// <param name="law">The normalized polynomial or rational spline radius law.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the round construction.</param>
    /// <returns>The resulting closed body.</returns>
    /// <remarks>A certified constant-radius round on a tapered triangular prism may continue to its sloping wall.
    /// Other constructions check the planar band at 33 evenly spaced stations from the selected vertex before fitting.</remarks>
    /// <exception cref="ArgumentException">The start vertex is outside the edge or the input is an open body.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge or tolerance is invalid.</exception>
    /// <exception cref="RoundBandException">The law exceeds the band at a tested station.</exception>
    /// <exception cref="NotSupportedException">The edge does not supply a supported planar band.</exception>
    /// <exception cref="InvalidOperationException">The round cannot be built on the selected support.</exception>
    public static BrepRecord RoundEdgeWithRadiusLaw(BrepRecord body, BrepEdgeId edge, BrepVertexId start, SplineRadiusLaw law,
        double tolerance = 1e-6)
    {
        var kernel = BrepConverter.ToKernel(body);
        return BuildVariableRound(kernel, edge, ReadVariableRoundEdge(kernel, edge), start, law, tolerance);
    }

    /// <summary>Rounds a straight edge with the radius law starting at its endpoint nearest the supplied point.</summary>
    /// <param name="body">The closed body containing the edge.</param>
    /// <param name="edge">The guiding edge ID in the record.</param>
    /// <param name="nearStart">A finite model-space hint. A tie selects the edge's intrinsic start.</param>
    /// <param name="law">The normalized polynomial or rational spline radius law.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the round construction.</param>
    /// <returns>The resulting closed body.</returns>
    /// <remarks>The same tapered-wedge continuation and planar-band checks apply as for the vertex overload.</remarks>
    public static BrepRecord RoundEdgeWithRadiusLaw(BrepRecord body, BrepEdgeId edge, Point3d nearStart, SplineRadiusLaw law,
        double tolerance = 1e-6)
    {
        if (!double.IsFinite(nearStart.X) || !double.IsFinite(nearStart.Y) || !double.IsFinite(nearStart.Z))
            throw new ArgumentException("The start hint must be finite.", nameof(nearStart));
        var kernel = BrepConverter.ToKernel(body);
        var guide = ReadVariableRoundEdge(kernel, edge);
        var first = CertifiedGeometry.Distance(guide.Curve.Evaluate(guide.Interval.Min), nearStart).Value;
        var last = CertifiedGeometry.Distance(guide.Curve.Evaluate(guide.Interval.Max), nearStart).Value;
        if (!(double.IsFinite(first) && double.IsFinite(last)))
            throw new ArithmeticException("The distances to the edge endpoints cannot be represented.");
        var start = last < first ? guide.EndVertex!.Value : guide.StartVertex!.Value;
        return BuildVariableRound(kernel, edge, guide, start, law, tolerance);
    }

    private static BrepEdge ReadVariableRoundEdge(Brep body, BrepEdgeId id)
    {
        if ((uint)id.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(id));
        var edge = body.GetEdge(id);
        if (edge.StartVertex is null || edge.EndVertex is null || edge.StartVertex == edge.EndVertex)
            throw new ArgumentException("A variable round requires two distinct endpoints.", nameof(id));
        return edge;
    }

    private static BrepRecord BuildVariableRound(Brep body, BrepEdgeId edge, BrepEdge guide, BrepVertexId start,
        SplineRadiusLaw law, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(law);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (start != guide.StartVertex && start != guide.EndVertex)
            throw new ArgumentException("The selected vertex must belong to the edge.", nameof(start));
        if (!body.IsManifoldSolid)
            throw new ArgumentException("A variable round requires a closed manifold solid.", nameof(body));

        if (law.Start > 0 && law.MinimumPositive == law.Maximum && law.End > 0 &&
            ExactRoundBuilder.TryRoundConstantLawOverTaperedWedge(body, edge, law.Start, tolerance, out var continued))
            return BrepConverter.ToRecord(continued);

        var reversed = start == guide.EndVertex;
        Span<double> stations = stackalloc double[RoundBandStationIntervals + 1];
        for (var i = 0; i < stations.Length; i++)
            stations[i] = i / (double)RoundBandStationIntervals;
        body.ValidateRoundBandLaw(edge, start, stations, law);
        if (!ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(body, edge, reversed ? law.Reverse() : law, out var result, tolerance))
            throw new InvalidOperationException("The variable round could not be fitted and trimmed on the selected edge.");
        return BrepConverter.ToRecord(result);
    }
}
