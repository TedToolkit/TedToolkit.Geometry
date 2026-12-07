// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts EdgeFaces and its frame evaluation in solidcore/src/nurbs/network/sources.rs.

namespace TedToolkit.Geometry;

/// <summary>A directed edge of a boundary source and the bounded face beside it.</summary>
/// <param name="Edge">The edge curve, interval, and direction along the chain.</param>
/// <param name="Surface">The spline face support in its own chart.</param>
/// <param name="Domain">The modeled part of the support chart.</param>
/// <param name="AlongFaceLoop">Whether the natural face loop follows the direction of the chain.</param>
public readonly record struct BoundaryNetworkEdgeSide(SurfaceBoundaryEdge Edge, BSplineSurface Surface, Bounds2d Domain,
    bool AlongFaceLoop);

/// <summary>The regular frame of the face beside one point of a boundary chain.</summary>
/// <param name="Normal">The unit normal of the face's parameter chart.</param>
/// <param name="Tangent">The unit projection of the requested tangent into that face.</param>
/// <param name="Outward">The outward unit vector orthogonal to the projected tangent.</param>
/// <param name="SecondForm">The normal second fundamental form in the tangent and outward directions, in that order.</param>
public readonly record struct BoundaryNetworkFaceFrame(Vector3d Normal, Vector3d Tangent, Vector3d Outward,
    SurfaceQuadraticForm SecondForm);

/// <summary>Finds the face beside a directed boundary chain and evaluates its frame.</summary>
public sealed class BoundaryNetworkFaceChain
{
    private const int ChordCount = 16;
    private readonly PreparedSide[] _sides;

    /// <summary>Prepares the directed face sides in chain order.</summary>
    /// <param name="sides">The edge pieces and their neighboring face supports.</param>
    /// <param name="cancellationToken">Cancels preparation of the edge samples.</param>
    /// <remarks>Sixteen chords per edge identify the side closest to a query point. The face derivatives are evaluated on the support.</remarks>
    /// <exception cref="ArgumentException">A side is missing or an edge interval or face domain is invalid.</exception>
    /// <exception cref="ArithmeticException">An edge sample cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BoundaryNetworkFaceChain(ReadOnlySpan<BoundaryNetworkEdgeSide> sides, CancellationToken cancellationToken = default)
    {
        if (sides.IsEmpty)
            throw new ArgumentException("At least one boundary edge requires an adjacent face.", nameof(sides));
        _sides = new PreparedSide[sides.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = sides[i];
            var curve = side.Edge.Curve;
            var range = side.Edge.Interval;
            if (curve is null || side.Surface is null || !(range.Length > 0 && double.IsFinite(range.Length) &&
                curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd))
                throw new ArgumentException("Each boundary side requires a bounded curve and an adjacent face.", nameof(sides));
            var domain = side.Surface.ValidateActiveDomain(side.Domain, nameof(sides));
            if (!(domain.Width > 0 && domain.Height > 0))
                throw new ArgumentException("Each adjacent face requires a positive-area support domain.", nameof(sides));
            var reversed = side.Edge.IsReversed;
            var chords = new LineSegment3d[ChordCount];
            var previous = curve.Evaluate(reversed ? range.Max : range.Min, reversed ? SplineKnotSide.Left : SplineKnotSide.Right);
            for (var j = 0; j < chords.Length; j++)
            {
                var fraction = (j + 1d) / chords.Length;
                var parameter = range.Evaluate(reversed ? 1 - fraction : fraction);
                var knotSide = reversed || j + 1 < chords.Length ? SplineKnotSide.Right : SplineKnotSide.Left;
                var current = curve.Evaluate(parameter, knotSide);
                if (!previous.IsFinite || !current.IsFinite)
                    throw new ArithmeticException("A boundary edge sample is nonfinite.");
                chords[j] = new(previous, current);
                previous = current;
            }
            _sides[i] = new(side.Surface, domain, side.AlongFaceLoop, chords);
        }
    }

    /// <summary>Evaluates the nearest adjacent face in the direction of the supplied boundary tangent.</summary>
    /// <param name="point">The finite spatial point on the boundary chain.</param>
    /// <param name="tangent">The requested boundary tangent. Either traversal direction can be supplied.</param>
    /// <param name="frame">The regular frame on success.</param>
    /// <returns>True when the face drop and regular fundamental form are available.</returns>
    /// <exception cref="ArgumentException">The point or tangent is nonfinite.</exception>
    public bool TryEvaluateFrame(Point3d point, Vector3d tangent, out BoundaryNetworkFaceFrame frame)
    {
        frame = default;
        if (!point.IsFinite || !tangent.IsFinite)
            throw new ArgumentException("A boundary frame requires a finite point and tangent.");
        PreparedSide? nearestSide = null;
        Vector3d nearestDirection = default;
        var distance = double.PositiveInfinity;
        foreach (var side in _sides)
            foreach (var chord in side.Chords)
            {
                if (!chord.End.OffsetFrom(chord.Start).TryNormalizeDirection(out var direction))
                    continue;
                var distanceToChord = chord.ClosestPointTo(point).Distance;
                if (!(distanceToChord < distance))
                    continue;
                nearestSide = side;
                nearestDirection = direction;
                distance = distanceToChord;
            }
        if (nearestSide is not { } nearest)
            return false;

        try
        {
            if (!nearest.Surface.TryDropPoint(point, out var foot, nearest.Domain))
                return false;
            var derivatives = nearest.Surface.EvaluateJet(foot.Parameters.X, foot.Parameters.Y);
            if (!derivatives.TryGetCurvature(out var form))
                return false;
            var normal = form.Normal;
            if (!tangent.Subtract(normal.Scale(tangent.Dot(normal))).TryNormalizeDirection(out var t))
                return false;
            var wire = nearest.Along ? nearestDirection : nearestDirection.Scale(-1);
            var outward = wire.Cross(normal);
            if (!outward.Subtract(t.Scale(outward.Dot(t))).TryNormalizeDirection(out var b))
                return false;
            var tt = SecondForm(form, t, t);
            var tb = SecondForm(form, t, b);
            var bb = SecondForm(form, b, b);
            if (!double.IsFinite(tt) || !double.IsFinite(tb) || !double.IsFinite(bb))
                return false;
            frame = new(normal, t, b, new(tt, tb, bb));
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static double SecondForm(SurfaceCurvature3d form, Vector3d a, Vector3d b) =>
        form.MaximumPrincipalCurvature * a.Dot(form.MaximumPrincipalDirection) * b.Dot(form.MaximumPrincipalDirection) +
        form.MinimumPrincipalCurvature * a.Dot(form.MinimumPrincipalDirection) * b.Dot(form.MinimumPrincipalDirection);

    private sealed record PreparedSide(BSplineSurface Surface, Bounds2d Domain, bool Along, LineSegment3d[] Chords);
}
