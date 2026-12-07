// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/stop.rs::stop_extension.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The stopped sheet and the face of the input extension that supplied each result face.</summary>
/// <param name="Body">The retained sheet.</param>
/// <param name="FaceSources">Face IDs in the input extension, in the result's face order.</param>
public sealed record BrepStopExtensionResult(Brep Body, ImmutableArray<BrepFaceId> FaceSources);

public sealed partial class Brep
{
    /// <summary>Stops a single-side rectangular extension at the bounded faces of a tool.</summary>
    /// <param name="original">The rectangular sheet before extension.</param>
    /// <param name="inside">One to 100,000 finite points inside the original sheet.</param>
    /// <param name="tool">The body or sheet supplying the stopping faces.</param>
    /// <param name="tolerance">The optional finite positive imprint tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels imprinting, side proofs, or face removal.</param>
    /// <returns>The portion joined to the original sheet, or null when there is no face cut or a far edge remains reachable.</returns>
    /// <remarks>The input extension and original must each be one rectangle in the same orthogonal affine chart.
    /// The extension grows one side, and sections must be straight. Result face sources refer to the input extension.</remarks>
    /// <exception cref="ArgumentException">The inside point list is invalid.</exception>
    /// <exception cref="ArgumentNullException">The original or tool is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The imprint tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">An inside point does not identify a piece of the original sheet.</exception>
    /// <exception cref="NotSupportedException">The extension, cut provenance, inside choice, or retained side cannot be proved.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepStopExtensionResult? StopExtension(Brep original, ReadOnlySpan<Point3d> inside, Brep tool,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(original);
        ArgumentNullException.ThrowIfNull(tool);
        cancellationToken.ThrowIfCancellationRequested();
        if (inside.Length is < 1 or > MaximumStopStarts)
            throw new ArgumentException("Supply between one and 100,000 points inside the original sheet.", nameof(inside));
        foreach (var point in inside)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!point.IsFinite)
                throw new ArgumentException("Inside points must be finite.", nameof(inside));
        }
        if (tolerance is { } zone && !(zone > 0 && double.IsFinite(zone)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var shortFace = original.ReadStopExtensionRectangle(cancellationToken);
        var longer = ReadStopExtensionRectangle(cancellationToken);
        var plane = shortFace.Plane;
        if (plane.Origin != longer.Plane.Origin || plane.AxisU != longer.Plane.AxisU || plane.AxisV != longer.Plane.AxisV ||
            !FloatingPointExpansion.TryDot(plane.AxisU, plane.AxisV, out var dot) || !FloatingPointExpansion.IsZero(dot))
            throw new NotSupportedException("The two rectangles must share one orthogonal affine chart.");

        var originalBox = shortFace.Bounds;
        var longBox = longer.Bounds;
        if (!longBox.Contains(originalBox.Min) || !longBox.Contains(originalBox.Max))
            throw new NotSupportedException("The extended rectangle must contain the original rectangle.");
        var moved = new[] { longBox.Min.X != originalBox.Min.X, longBox.Max.X != originalBox.Max.X,
            longBox.Min.Y != originalBox.Min.Y, longBox.Max.Y != originalBox.Max.Y };
        if (moved.Count(side => side) != 1)
            throw new NotSupportedException("The extension must grow exactly one side of the rectangle.");
        var sideIndex = Array.IndexOf(moved, true);
        var alongU = sideIndex < 2;
        var sign = (sideIndex & 1) == 0 ? -1d : 1d;
        var direction = (alongU ? plane.AxisU : plane.AxisV).Scale(sign);
        var far = longer.Sides[sideIndex];
        var past = alongU ? originalBox.U : originalBox.V;
        var lateral = alongU ? originalBox.V : originalBox.U;
        var threshold = sign > 0 ? past.Max : past.Min;
        var uAxis = new RoundedVector3d(plane.AxisU);
        var vAxis = new RoundedVector3d(plane.AxisV);
        var uSquare = uAxis.LengthSquared();
        var vSquare = vAxis.LengthSquared();
        var axialLength = (alongU ? uAxis : vAxis).ScaledLength();
        var lateralLength = (alongU ? vAxis : uAxis).ScaledLength();
        var size = plane.Evaluate(originalBox.Max.X, originalBox.Max.Y)
            .OffsetFrom(plane.Evaluate(originalBox.Min.X, originalBox.Min.Y)).Length;
        var accept = 10 * Math.Max(shortFace.MaximumTolerance, size * 1e-9);
        if (!(accept > 0 && double.IsFinite(accept)))
            throw new NotSupportedException("The original rectangle cannot establish a finite picking tolerance.");

        var imprint = ImprintSections(tool, tolerance, cancellationToken, trackProvenance: true);
        var current = imprint.Body;
        if (current._faces.Length == _faces.Length)
            return null;
        var edits = imprint.Edits!;
        if (imprint.OmittedSections is { Count: > 0 })
            throw new NotSupportedException("A stopping section has no complete edge after imprinting.");
        var cuts = new bool[current._edges.Length];
        var farPieces = new List<BrepEdgeId>();
        for (var i = 0; i < cuts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = edits.GetEdgeSource(i);
            cuts[i] = source >= _edges.Length;
            if (source == far.Index)
                farPieces.Add(new(i));
        }
        foreach (var id in imprint.Edges.Values)
            if (!cuts[id.Index])
                throw new NotSupportedException("A reused extension edge has unresolved cutter provenance.");
        if (farPieces.Count == 0)
            throw new NotSupportedException("No source can identify the extended rectangle's far boundary.");

        var limits = new double[cuts.Length];
        for (var i = 0; i < cuts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!cuts[i])
                continue;
            var edge = current._edges[i];
            if (!IsAffineBooleanEdge(edge.Curve) || !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)))
                throw new NotSupportedException("A stopping section is not a bounded straight edge.");
            var first = Enclose(edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right));
            var last = Enclose(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
            var depth = Math.Min(first.Depth.Low, last.Depth.Low);
            var discrepancy = Math.Max(first.Discrepancy, last.Discrepancy);
            if (!(discrepancy <= accept))
                throw new NotSupportedException("The section does not stay within the rectangle's affine span.");
            if (depth <= accept)
            {
                var uses = current.GetRadialEdgeUses(new(i));
                if (uses.Length != 1)
                    throw new NotSupportedException("The stopping body already meets the original sheet.");
                if (Math.Max(first.Depth.High, last.Depth.High) > accept)
                    throw new NotSupportedException("A boundary-only contact straddles the original sheet.");
                cuts[i] = false;
                continue;
            }

            // For the common rectangle the nearest-point vector projects along the growth axis.
            // Its possible transverse error divided by its least axial length bounds the unit-vector error.
            var angleError = ((RoundedInterval)discrepancy).TightDivide(depth);
            limits[i] = ((RoundedInterval)StopMaximumForwardPart).TightSubtract(angleError).Low;
        }

        var keep = new bool[current._faces.Length];
        var pending = new Queue<BrepFaceId>();
        foreach (var point in inside)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!plane.TryDropPoint(point, out _, originalBox, maximumDistance: accept))
                throw new InvalidOperationException("An inside point does not identify a piece of the original sheet.");
            var best = double.PositiveInfinity;
            var next = double.PositiveInfinity;
            var closest = default(BrepFaceId);
            for (var i = 0; i < current._faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                // An outside projection can fall within the usual trim membership halo. Its
                // distance must be measured to the trim instead of to the untrimmed support.
                var picked = current.SearchClosestPoints(point, FaceQueryTolerance, single: true,
                    faceId: new(i), trimMembershipTolerance: 0);
                if (picked is not [{ Distance: var distance }] || !double.IsFinite(distance))
                    continue;
                if (distance < best)
                    (best, next, closest) = (distance, best, new(i));
                else if (distance < next)
                    next = distance;
            }
            if (best > accept)
                throw new InvalidOperationException("An inside point does not identify an imprinted piece.");
            if (next <= accept && next - best <= current.Tolerance)
                throw new NotSupportedException("An inside point is equally near two imprinted pieces.");
            Retain(closest);
        }
        while (pending.TryDequeue(out var face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var edge in current.GetFaceEdgeIds(face))
                if (!cuts[edge.Index])
                    foreach (var use in current.GetRadialEdgeUses(edge))
                        Retain(use.Face);
        }
        foreach (var edge in farPieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var use in current.GetRadialEdgeUses(edge))
                if (keep[use.Face.Index])
                    return null;
        }

        for (var i = 0; i < cuts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!cuts[i])
                continue;
            foreach (var use in current.GetRadialEdgeUses(new(i)))
            {
                if (!keep[use.Face.Index])
                    continue;
                var maximum = limits[i];
                if (!(maximum > -1) || current.GetEdgeUseSideAlong(use, new(use.Face, false), direction, maximum,
                        cancellationToken).Status != BrepEdgeUseSideAlongStatus.Within)
                    throw new NotSupportedException("A retained piece runs past the stopping body or its side cannot be proved.");
            }
        }

        var removed = new List<BrepFaceId>();
        var sources = ImmutableArray.CreateBuilder<BrepFaceId>();
        for (var i = 0; i < keep.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!keep[i])
            {
                removed.Add(new(i));
                continue;
            }
            var source = edits.GetFaceSource(i);
            if ((uint)source >= (uint)_faces.Length)
                throw new InvalidOperationException("A retained face has no source face in the input extension.");
            sources.Add(new(source));
        }
        var result = removed.Count == 0 ? current : current.RemoveFaces(removed.ToArray(), cancellationToken);
        return new(result, sources.ToImmutable());

        void Retain(BrepFaceId face)
        {
            if (keep[face.Index])
                return;
            keep[face.Index] = true;
            pending.Enqueue(face);
        }

        (RoundedInterval Depth, double Discrepancy) Enclose(Point3d point)
        {
            var delta = new RoundedVector3d(point) - new RoundedVector3d(plane.Origin);
            var u = delta.Dot(uAxis).TightDivide(uSquare);
            var v = delta.Dot(vAxis).TightDivide(vSquare);
            var transverse = alongU ? v : u;
            var error = (delta - uAxis * u - vAxis * v).ScaledLength();
            var lateralExcess = Math.Max(0, Math.Max(((RoundedInterval)lateral.Min).TightSubtract(transverse).High,
                transverse.TightSubtract(lateral.Max).High));
            var discrepancy = error.TightAdd(((RoundedInterval)lateralExcess).TightMultiply(lateralLength)).High;
            var depth = (alongU ? u : v).TightSubtract(threshold).TightMultiply(sign).TightMultiply(axialLength);
            return (depth, discrepancy);
        }
    }

    private (PlanarSurface3d Plane, Bounds2d Bounds, BrepEdgeId[] Sides, double MaximumTolerance)
        ReadStopExtensionRectangle(CancellationToken cancellationToken)
    {
        if (_faces is not [var face] || !IsSheet || face.Loops is not [var outer] ||
            !TryEnclosePlanarSideNormal(face, out _))
            throw new NotSupportedException("Stopping an extension requires a single affine rectangular sheet.");
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)
            ?? throw new NotSupportedException("The rectangle has no affine parameterization.");
        var domain = face.Surface.ActiveSurfaceBounds;
        if (face.Plane is null && !IsExactStopExtensionChart(plane, face.Surface))
            throw new NotSupportedException("The stored spline does not exactly realize its affine chart.");
        var loop = GetLoop(outer);
        if (loop.TrimCount != 4 || _edges.Length != 4)
            throw new NotSupportedException("An extension rectangle must have four straight outer edges.");
        var traces = new (BrepEdgeId Edge, Point2d A, Point2d B)[4];
        var bounds = Bounds2d.Empty;
        var maximumTolerance = Tolerance;
        for (var i = 0; i < traces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            var range = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
            if (trim.Edge is not { } id || !IsAffineBooleanEdge(GetEdge(id).Curve) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not { } uv || !IsAffineBooleanEdge(uv))
                throw new NotSupportedException("A rectangle edge or its trim is not affine.");
            var edge = GetEdge(id);
            var limit = Math.Max(Tolerance, Math.Max(face.Tolerance, edge.Tolerance));
            var a = ReadBoundaryPoint(uv.ControlPoints[0], edge, edge.Interval.Min, SplineKnotSide.Right, limit);
            var b = ReadBoundaryPoint(uv.ControlPoints[1], edge, edge.Interval.Max, SplineKnotSide.Left, limit);
            traces[i] = trim.IsReversed ? (id, b, a) : (id, a, b);
            bounds = bounds.Include(a).Include(b);
            maximumTolerance = Math.Max(maximumTolerance, edge.Tolerance);
        }
        if (!(bounds.Width > 0 && bounds.Height > 0 && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)))
            throw new NotSupportedException("The rectangle's extent is empty or nonfinite.");
        var sides = new BrepEdgeId?[4];
        for (var i = 0; i < traces.Length; i++)
        {
            var (edge, a, b) = traces[i];
            var side = -1;
            if (a.X == b.X && Math.Min(a.Y, b.Y) == bounds.Min.Y && Math.Max(a.Y, b.Y) == bounds.Max.Y)
                side = a.X == bounds.Min.X ? 0 : a.X == bounds.Max.X ? 1 : -1;
            if (a.Y == b.Y && Math.Min(a.X, b.X) == bounds.Min.X && Math.Max(a.X, b.X) == bounds.Max.X)
                side = a.Y == bounds.Min.Y ? 2 : a.Y == bounds.Max.Y ? 3 : -1;
            if (side < 0 || sides[side].HasValue || b != traces[(i + 1) % traces.Length].A)
                throw new NotSupportedException("The four authored trims must form the complete rectangle in chart order.");
            sides[side] = edge;
        }
        return (plane, bounds, Array.ConvertAll(sides, side => side!.Value), maximumTolerance);

        Point2d ReadBoundaryPoint(Point3d uv, BrepEdge edge, double parameter, SplineKnotSide side, double limit)
        {
            var chart = new Point2d(uv.X, uv.Y);
            if (uv.Z != 0 || !domain.Contains(chart))
                throw new NotSupportedException("A rectangle trim lies outside its affine chart.");
            var point = edge.Curve.Evaluate(parameter, side);
            var error = (new RoundedVector3d(plane.Origin) - new RoundedVector3d(point)) +
                new RoundedVector3d(plane.AxisU) * uv.X + new RoundedVector3d(plane.AxisV) * uv.Y;
            if (!(error.ScaledLength().High <= limit))
                throw new NotSupportedException("A rectangle edge does not follow its affine trim.");
            return chart;
        }
    }

    private static bool IsExactStopExtensionChart(PlanarSurface3d plane, BSplineSurface surface)
    {
        var bounds = surface.ActiveSurfaceBounds;
        for (var i = 0; i < 4; i++)
        {
            var u = i < 2 ? bounds.Min.X : bounds.Max.X;
            var v = (i & 1) == 0 ? bounds.Min.Y : bounds.Max.Y;
            var point = surface.ControlPoints[i];
            if (!Matches(plane.Origin.X, plane.AxisU.X, plane.AxisV.X, point.X, u, v) ||
                !Matches(plane.Origin.Y, plane.AxisU.Y, plane.AxisV.Y, point.Y, u, v) ||
                !Matches(plane.Origin.Z, plane.AxisU.Z, plane.AxisV.Z, point.Z, u, v))
                return false;
        }
        return true;

        static bool Matches(double origin, double axisU, double axisV, double point, double u, double v)
        {
            if (!FloatingPointExpansion.TryProduct(axisU, u, out var alongU) ||
                !FloatingPointExpansion.TryProduct(axisV, v, out var alongV))
                return false;
            var sum = FloatingPointExpansion.Add(FloatingPointExpansion.Add(alongU, alongV), [origin]);
            return FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(sum, [point]));
        }
    }
}
