// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail/edge/curve searches in fillet_executive/session/law_corners.rs and
// blend/law_corners.rs::curve_between. The four failures are error/blend/law_corner.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The missing geometry at a corner between two radius-law pieces.</summary>
public enum RadiusLawCornerSearch
{
    /// <summary>No edge on the side has the corner's two rail points as its ends.</summary>
    CornerEdge,
    /// <summary>No intersection curve of the two pieces runs between the rail points.</summary>
    Crossing,
    /// <summary>The section misses an end of its selected edge.</summary>
    CurveBetweenEnds,
    /// <summary>The two piece faces share no edge.</summary>
    SharedEdge,
}

/// <summary>The zero-based position and failed search in a sequence of radius-law corners.</summary>
public readonly record struct RadiusLawCornerNotFound(int Corner, RadiusLawCornerSearch Search);

/// <summary>The source edge and rail points retained before separating two pieces of a radius-law round.</summary>
public sealed class BrepRadiusLawCorner
{
    internal BrepRadiusLawCorner(int index, BrepEdgeId shared, Point3d start, Point3d end, double tolerance,
        double edgeTolerance) => (Index, SharedEdge, Start, End, _modelTolerance, Tolerance) =
        (index, shared, start, end, tolerance, Math.Max(edgeTolerance, tolerance));
    private readonly double _modelTolerance;
    /// <summary>The zero-based corner in the input piece sequence.</summary>
    public int Index { get; }
    /// <summary>The original shared edge, in the input body's slots.</summary>
    public BrepEdgeId SharedEdge { get; }
    /// <summary>The original start vertex position.</summary>
    public Point3d Start { get; }
    /// <summary>The original end vertex position.</summary>
    public Point3d End { get; }
    /// <summary>The endpoint tolerance including the original shared edge allowance.</summary>
    public double Tolerance { get; }

    /// <summary>Intersects the two complete spline charts and selects the first section joining the rail points.</summary>
    public bool TryFindPeakCrossing(BSplineSurface first, BSplineSurface second,
        [NotNullWhen(true)] out BSplineCurve? crossing, out RadiusLawCornerNotFound? failure)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        var sections = SurfaceIntersections.IntersectSplines(first, first.ActiveSurfaceBounds, second,
            second.ActiveSurfaceBounds, _modelTolerance / 4);
        foreach (var section in sections.Curves)
            if (CurveBetween(section.Curve, Start, End) is { } curve)
            {
                crossing = curve;
                failure = null;
                return true;
            }
        crossing = null;
        failure = new(Index, RadiusLawCornerSearch.Crossing);
        return false;
    }

    /// <summary>Locates the corner edge on a separated side and orients a copy of its section to that edge's vertices.</summary>
    public bool TryPrepareSide(Brep piece, BrepFaceId face, BSplineCurve section, out BrepEdgeId? edge,
        [NotNullWhen(true)] out BSplineCurve? oriented, out RadiusLawCornerNotFound? failure)
    {
        ArgumentNullException.ThrowIfNull(piece);
        ArgumentNullException.ThrowIfNull(section);
        edge = null;
        oriented = null;
        foreach (var id in piece.GetFaceEdgeIds(face))
        {
            var candidate = piece.GetEdge(id);
            if (candidate.StartVertex is not { } from || candidate.EndVertex is not { } to)
                continue;
            var start = piece.GetVertex(from).Point;
            var end = piece.GetVertex(to).Point;
            if (!Match(start, end, Start, End) && !Match(end, start, Start, End))
                continue;
            oriented = CurveBetween(section, start, end);
            if (oriented is null)
            {
                failure = new(Index, RadiusLawCornerSearch.CurveBetweenEnds);
                return false;
            }
            edge = id;
            failure = null;
            return true;
        }
        failure = new(Index, RadiusLawCornerSearch.CornerEdge);
        return false;
    }

    private BSplineCurve? CurveBetween(BSplineCurve curve, Point3d from, Point3d to)
    {
        var start = curve.Evaluate(curve.DomainStart);
        var end = curve.Evaluate(curve.DomainEnd);
        if (Match(start, end, from, to))
            return BSplineCurve.FromControlNet(curve.Degree, curve.ControlPoints, curve.Knots, curve.Weights);
        return Match(end, start, from, to) ? curve.Reverse().Reparameterize(new(curve.DomainStart, curve.DomainEnd)) : null;
    }

    private bool Match(Point3d start, Point3d end, Point3d from, Point3d to) =>
        Within(start.OffsetFrom(from)) && Within(end.OffsetFrom(to));

    private bool Within(Vector3d difference) =>
        !(Math.Abs(difference.X) > Tolerance || Math.Abs(difference.Y) > Tolerance ||
          Math.Abs(difference.Z) > Tolerance || difference.LengthSquared > Tolerance * Tolerance);
}

public sealed partial class Brep
{
    /// <summary>Finds the first edge shared by the radius-law piece faces, in the first face's boundary order.</summary>
    public bool TryLocateRadiusLawCorner(int corner, BrepFaceId before, BrepFaceId after, double tolerance,
        [NotNullWhen(true)] out BrepRadiusLawCorner? located, out RadiusLawCornerNotFound? failure)
    {
        if (corner < 0) throw new ArgumentOutOfRangeException(nameof(corner));
        if (!(double.IsFinite(tolerance) && tolerance / 4 > 0)) throw new ArgumentOutOfRangeException(nameof(tolerance));
        _ = RequireFaceForQuery(after);
        foreach (var id in GetFaceEdgeIds(before))
        {
            foreach (var use in GetRadialEdgeUses(id))
            {
                if (use.Face != after) continue;
                var edge = GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    throw new InvalidOperationException("A shared radius-law corner edge is missing an endpoint.");
                located = new(corner, id, GetVertex(start).Point, GetVertex(end).Point, tolerance, edge.Tolerance);
                failure = null;
                return true;
            }
        }
        located = null;
        failure = new(corner, RadiusLawCornerSearch.SharedEdge);
        return false;
    }
}
