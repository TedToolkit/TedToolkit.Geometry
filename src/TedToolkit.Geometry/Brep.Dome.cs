// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's topology/brep/dome.rs and solidcore-ops/src/dome.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The meridian constructed above the face rim.</summary>
public enum DomeShape
{
    /// <summary>Uses a quarter-ellipse meridian above a star-shaped rim.</summary>
    Elliptical,
    /// <summary>Uses the sphere through a circular rim and the requested apex.</summary>
    Spherical,
}

/// <summary>The reason a dome could not be constructed on the selected face.</summary>
public enum DomeRefusal
{
    /// <summary>The dome was built successfully.</summary>
    None,
    /// <summary>The chosen face is not planar.</summary>
    NotPlanar,
    /// <summary>The face has more than one boundary loop.</summary>
    Holes,
    /// <summary>The outline could not be read as a closed sequence of supported edges.</summary>
    OpenOutline,
    /// <summary>The outline does not have a provable consistent turn about its centroid.</summary>
    NotStar,
    /// <summary>The height is zero or negative.</summary>
    NonPositiveHeight,
    /// <summary>The height is not finite.</summary>
    NonFiniteHeight,
    /// <summary>A spherical dome requires one complete circular edge.</summary>
    SphericalNeedsCircle,
    /// <summary>An inward dome is outside the supported construction.</summary>
    ReverseNotSupported,
    /// <summary>The source or sewn result is not a closed manifold solid.</summary>
    NotSolid,
}

public sealed partial class Brep
{
    /// <summary>Replaces a planar face of a solid with a domed cap sewn to its boundary.</summary>
    /// <param name="face">The planar face in this snapshot.</param>
    /// <param name="height">The positive distance from the face centroid to the apex along the outward normal.</param>
    /// <param name="shape">The meridian shape of the dome.</param>
    /// <param name="result">The sewn body on success.</param>
    /// <param name="refusal">The reason the operation could not construct a dome.</param>
    /// <param name="reverse">Requests an inward dome.</param>
    /// <param name="cancellationToken">Cancels boundary reading and face removal.</param>
    /// <returns>True when the cap fits the face outline and sews into a closed solid.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face index or shape is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public bool TryCreateDome(BrepFaceId face, double height, DomeShape shape, [NotNullWhen(true)] out Brep? result,
        out DomeRefusal refusal, bool reverse = false, CancellationToken cancellationToken = default)
    {
        var target = RequireFaceForQuery(face);
        if (shape is not (DomeShape.Elliptical or DomeShape.Spherical))
            throw new ArgumentOutOfRangeException(nameof(shape));
        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        refusal = reverse ? DomeRefusal.ReverseNotSupported :
            !double.IsFinite(height) ? DomeRefusal.NonFiniteHeight :
            height <= 0 ? DomeRefusal.NonPositiveHeight : DomeRefusal.None;
        if (refusal != DomeRefusal.None)
            return false;
        if (!IsManifoldSolid)
        {
            refusal = DomeRefusal.NotSolid;
            return false;
        }

        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        if (target.Plane is null && !target.Surface.IsPlanar(Math.Max(tolerance, target.Tolerance)))
        {
            refusal = DomeRefusal.NotPlanar;
            return false;
        }
        if (target.Loops.Length != 1)
        {
            refusal = target.Loops.IsEmpty ? DomeRefusal.OpenOutline : DomeRefusal.Holes;
            return false;
        }

        try
        {
            var use = ReadOutwardFaceUse(face);
            var boundary = GetFaceBoundaryCurves(use, BrepFaceBoundaryCurveMode.Spatial, cancellationToken)[0].Curves;
            if (boundary.IsEmpty || !TryGetFaceAreaCentroid(face, out var measure, relativeTolerance: 1e-12) ||
                !TryGetFaceNormalAtUv(use, target.Surface.ActiveSurfaceBounds.Midpoint, out var oriented))
            {
                refusal = DomeRefusal.OpenOutline;
                return false;
            }
            var center = measure.Centroid;
            var axis = oriented.Direction;
            var rim = new BSplineCurve[boundary.Length];
            for (var i = 0; i < boundary.Length; i++)
            {
                var occurrence = boundary[i];
                if (occurrence.Spatial is not { } edge)
                {
                    refusal = DomeRefusal.OpenOutline;
                    return false;
                }
                var spline = BrepCurveGeometry.ToBoundedSpline(edge.Curve, edge.Interval, tolerance);
                rim[i] = occurrence.IsReversed ? spline.Reverse() : spline;
            }
            for (var i = 0; i < rim.Length; i++)
            {
                var next = rim[(i + 1) % rim.Length];
                if (rim[i].Evaluate(rim[i].DomainEnd).OffsetFrom(next.Evaluate(next.DomainStart)).Length <= tolerance)
                    continue;
                refusal = DomeRefusal.OpenOutline;
                return false;
            }

            var radius = 0d;
            if (shape == DomeShape.Spherical)
            {
                if (rim.Length != 1 || !rim[0].TryReadOffsetCircle(tolerance / 8, out var circle, out var sweep) ||
                    sweep != Math.Tau || circle.Center.OffsetFrom(center).Length > tolerance)
                {
                    refusal = DomeRefusal.SphericalNeedsCircle;
                    return false;
                }
                radius = circle.Radius;
            }
            var runs = ReadDomeRuns(rim);
            var sheets = new Brep[runs.Count + 1];
            var previousTurn = 0;
            for (var i = 0; i < runs.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var run = runs[i];
                var edge = JoinDomeRun(run);
                var turn = 0;
                var built = shape == DomeShape.Spherical
                    ? DomeSurfaces.TryCreateSphericalPatch(edge, center, axis, height, radius, out var patch)
                    : DomeSurfaces.TryCreateEllipticalPatch(edge, center, axis, height, out patch, out turn, tolerance);
                if (!built || patch is null || previousTurn != 0 && previousTurn != turn)
                {
                    refusal = DomeRefusal.NotStar;
                    return false;
                }
                previousTurn = turn;
                var inward = turn < 0;
                if (shape == DomeShape.Spherical)
                {
                    var mid = edge.EvaluateWithDerivative(double.Lerp(edge.DomainStart, edge.DomainEnd, .5));
                    inward = mid.Point.OffsetFrom(center).Cross(mid.Derivative).Dot(axis) < 0;
                }
                sheets[i + 1] = BuildDomeRunSheet(patch, run.Length, tolerance, inward, cancellationToken);
            }
            sheets[0] = RemoveFaces([face], cancellationToken);
            var stitched = BrepStitcher.ClosePreparedOpenings(sheets, tolerance, preserveSourceData: true);
            if (!stitched.ProducesSolid)
            {
                refusal = DomeRefusal.NotSolid;
                return false;
            }
            result = stitched.Body;
            return true;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            refusal = DomeRefusal.OpenOutline;
            return false;
        }
    }

    private static List<BSplineCurve[]> ReadDomeRuns(BSplineCurve[] rim)
    {
        var corners = new bool[rim.Length];
        var start = 0;
        var cosine = Math.Cos(Math.PI / 360);
        for (var i = 0; i < rim.Length; i++)
        {
            var current = rim[i];
            var next = rim[(i + 1) % rim.Length];
            var outgoing = current.EvaluateWithDerivative(current.DomainEnd, SplineKnotSide.Left).Derivative;
            var incoming = next.EvaluateWithDerivative(next.DomainStart, SplineKnotSide.Right).Derivative;
            corners[i] = !outgoing.TryNormalizeDirection(out var a) || !incoming.TryNormalizeDirection(out var b) || a.Dot(b) < cosine;
            if (corners[i])
                start = (i + 1) % rim.Length;
        }

        var runs = new List<BSplineCurve[]>();
        var run = new List<BSplineCurve>();
        for (var step = 0; step < rim.Length; step++)
        {
            var i = (start + step) % rim.Length;
            run.Add(rim[i]);
            if (corners[i])
            {
                runs.Add(run.ToArray());
                run.Clear();
            }
        }
        if (run.Count != 0)
            runs.Add(run.ToArray());
        return runs;
    }

    private static BSplineCurve JoinDomeRun(BSplineCurve[] run)
    {
        if (run.Length == 1)
            return run[0];
        var pieces = new BSplineJoinSegment[run.Length];
        for (var i = 0; i < run.Length; i++)
            pieces[i] = new(run[i].Reparameterize(new(i, i + 1)));
        return BSplineCurve.Join(pieces) ?? throw new ArithmeticException("The dome run has a discontinuous rim.");
    }

    private static Brep BuildDomeRunSheet(BSplineSurface patch, int pieces, double tolerance, bool inward,
        CancellationToken cancellationToken)
    {
        var sheet = BrepPrimitives.CreateSurfaceSheetCore(patch, null, null, tolerance, inward, null, out var sides);
        if (pieces == 1)
            return sheet;
        if (sides[0] is not { } rim)
            throw new ArithmeticException("The dome run has no base edge.");
        var vertices = new List<BrepVertex>(sheet.Vertices.ToArray());
        var split = new List<(double Parameter, BrepVertexId Vertex)>(pieces - 1);
        var edge = sheet.GetEdge(rim);
        for (var i = 1; i < pieces; i++)
        {
            split.Add((i, new(vertices.Count)));
            vertices.Add(new(edge.Curve.Evaluate(i)));
        }
        return sheet.ApplyBoundarySplits(vertices.ToArray(), new() { [rim] = split }, cancellationToken,
            preserveMatchedTrimParameters: true).Body;
    }
}
