// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the clearance cells and paired subdivision in topology/brep/validation/pointers.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal readonly record struct ClearancePiece(
    ICurve3d? Curve, BrepFaceSurface3d? Surface, CertifiedFaceTrims? Trims,
    ParameterInterval Range, Bounds2d Rectangle, RoundedVector3d? Point, bool WholeSupport)
{
    internal static ClearancePiece AtPoint(RoundedVector3d point) => new(null, null, null, default, default, point, false);

    internal static ClearancePiece OnCurve(BrepEdge edge) => new(edge.Curve, null, null, edge.Interval, default, default, false);

    internal static ClearancePiece OnFace(BrepFaceSurface3d surface, CertifiedFaceTrims? trims, bool wholeSupport) =>
        new(null, surface, trims, default, surface.Domain, default, wholeSupport);

    internal bool TryGetBounds(out Bounds3d bounds, out bool hasMember)
    {
        bounds = default;
        hasMember = true;
        if (Curve is { } curve)
            return ClearanceSearch.TryGetCurveBounds(curve, Range, out bounds);
        if (Surface is not { } support)
            return Point is { } point && CertifiedSplinePieceBounds.TryMakeBounds(point.X, point.Y, point.Z, out bounds);

        var location = Trims?.Classify(Rectangle);
        if (location == false)
            return true;
        hasMember = WholeSupport || location == true;
        return support.TryGetCertifiedPieceBounds(Rectangle, out bounds);
    }

    internal bool TryGetMidpointBounds(out Bounds3d bounds)
    {
        bounds = default;
        if (Point is { } point)
            return CertifiedSplinePieceBounds.TryMakeBounds(point.X, point.Y, point.Z, out bounds);
        if (Curve is not { } curve)
            return false;

        var parameter = Range.Evaluate(.5);
        var side = parameter == Range.Max && Range.Min < Range.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
        return ClearanceSearch.TryGetCurvePoint(curve, parameter, side, out point) &&
            CertifiedSplinePieceBounds.TryMakeBounds(point.X, point.Y, point.Z, out bounds);
    }

    internal int Split(Span<ClearancePiece> children)
    {
        if (Curve is not null)
        {
            var mid = Range.Evaluate(.5);
            if (!(Range.Min < mid && mid < Range.Max))
                return 0;
            children[0] = this with { Range = new(Range.Min, mid) };
            children[1] = this with { Range = new(mid, Range.Max) };
            return 2;
        }
        if (Surface is null)
            return 0;
        var min = Rectangle.Min;
        var max = Rectangle.Max;
        var middle = new Point2d(Rectangle.U.Evaluate(.5), Rectangle.V.Evaluate(.5));
        var alongU = min.X < middle.X && middle.X < max.X;
        var alongV = min.Y < middle.Y && middle.Y < max.Y;
        if (alongU && alongV)
        {
            children[0] = this with { Rectangle = new(min, middle) };
            children[1] = this with { Rectangle = new(min.X, middle.Y, middle.X, max.Y) };
            children[2] = this with { Rectangle = new(middle.X, min.Y, max.X, middle.Y) };
            children[3] = this with { Rectangle = new(middle, max) };
            return 4;
        }
        if (!alongU && !alongV)
            return 0;
        children[0] = this with
        {
            Rectangle = alongU ? new(min.X, min.Y, middle.X, max.Y) : new(min.X, min.Y, max.X, middle.Y),
        };
        children[1] = this with
        {
            Rectangle = alongU ? new(middle.X, min.Y, max.X, max.Y) : new(min.X, middle.Y, max.X, max.Y),
        };
        return 2;
    }
}

internal static class ClearanceSearch
{
    internal static (BrepClearanceStatus Status, double? Witness) Compare(ClearancePiece source, ClearancePiece target,
        double radius, double obstacleZone, int boxLimit, CancellationToken cancellationToken)
    {
        var pending = new Queue<(ClearancePiece First, ClearancePiece Second)>();
        pending.Enqueue((source, target));
        var unresolved = false;
        var children = new ClearancePiece[4];
        for (var i = 0; pending.TryDequeue(out var pair); i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i >= boxLimit)
                return (BrepClearanceStatus.Inconclusive, null);
            if (!pair.Second.TryGetBounds(out var b, out var targetHasMember))
            {
                unresolved = true;
                continue;
            }
            // A certified outside trim cell contributes no geometry.
            if (b.IsInitial)
                continue;
            if (!pair.First.TryGetBounds(out var a, out var sourceHasMember))
            {
                unresolved = true;
                continue;
            }

            if (LowerDistance(a, b, obstacleZone) >= radius)
                continue;
            if (sourceHasMember && targetHasMember)
            {
                var upper = UpperDistance(a, b);
                if (upper < radius)
                    return (BrepClearanceStatus.Contact, upper);
            }
            // A pair of enclosed curve points can prove contact before a long overlap is subdivided.
            if (i == 0 && pair.First.TryGetMidpointBounds(out var midpointA) &&
                pair.Second.TryGetMidpointBounds(out var midpointB))
            {
                var upper = UpperDistance(midpointA, midpointB);
                if (upper < radius)
                    return (BrepClearanceStatus.Contact, upper);
            }

            var splitFirst = a.Size.MaximumMagnitude >= b.Size.MaximumMagnitude;
            var count = (splitFirst ? pair.First : pair.Second).Split(children);
            if (count == 0)
            {
                splitFirst = !splitFirst;
                count = (splitFirst ? pair.First : pair.Second).Split(children);
            }
            if (count == 0)
                unresolved = true;
            for (var j = 0; j < count; j++)
                pending.Enqueue(splitFirst ? (children[j], pair.Second) : (pair.First, children[j]));
        }
        return (unresolved ? BrepClearanceStatus.Inconclusive : BrepClearanceStatus.Clear, null);
    }

    internal static bool TryGetCurvePoint(ICurve3d curve, double parameter, SplineKnotSide side,
        out RoundedVector3d point)
    {
        point = default;
        try
        {
            return double.IsFinite(parameter) && curve.DomainStart <= parameter && parameter <= curve.DomainEnd &&
                CertifiedCurveSegments.TryGetPoint(curve, parameter, side, out point);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal static bool TryGetCurveBounds(ICurve3d curve, ParameterInterval interval, out Bounds3d bounds)
    {
        bounds = default;
        if (!(double.IsFinite(interval.Min) && double.IsFinite(interval.Max) &&
            curve.DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= curve.DomainEnd))
            return false;
        try
        {
            if (curve is BSplineCurve spline && spline.TryGetCertifiedPieceBounds(interval, out bounds))
                return true;
            if (!CertifiedCurveSegments.TryReadProfile(curve, interval, out var controls))
                return false;
            foreach (var hull in controls)
            {
                if (!CertifiedSplinePieceBounds.TryEnclose(hull, 1, out var box))
                    return false;
                bounds = bounds.IsInitial ? box : bounds.Union(box);
            }
            return !bounds.IsInitial;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal static double LowerDistance(Bounds3d a, Bounds3d b, double zone)
    {
        return Length(new(
            Gap(a.Min.X, a.Max.X, b.Min.X, b.Max.X),
            Gap(a.Min.Y, a.Max.Y, b.Min.Y, b.Max.Y),
            Gap(a.Min.Z, a.Max.Z, b.Min.Z, b.Max.Z)), upper: false);

        double Gap(double a0, double a1, double b0, double b1)
        {
            var lower = Math.Max(((Interval)b0 - a1 - zone).Low, ((Interval)a0 - b1 - zone).Low);
            return double.IsNaN(lower) ? 0 : Math.Max(0, lower);
        }
    }

    internal static double UpperDistance(Bounds3d a, Bounds3d b) =>
        Length(new(
            (new Interval(a.Min.X, a.Max.X) - new Interval(b.Min.X, b.Max.X)).Magnitude,
            (new Interval(a.Min.Y, a.Max.Y) - new Interval(b.Min.Y, b.Max.Y)).Magnitude,
            (new Interval(a.Min.Z, a.Max.Z) - new Interval(b.Min.Z, b.Max.Z)).Magnitude), upper: true);

    private static double Length(Vector3d direction, bool upper)
    {
        var scale = direction.MaximumMagnitude;
        if (scale == 0)
            return 0;
        if (!double.IsFinite(scale))
            return upper ? double.PositiveInfinity : double.IsPositiveInfinity(scale) ? double.MaxValue : 0;
        var squared = ((Interval)direction.X).TightDivide(scale).Square() + ((Interval)direction.Y).TightDivide(scale).Square() +
            ((Interval)direction.Z).TightDivide(scale).Square();
        var root = Math.Sqrt(Math.Max(0, upper ? squared.High : squared.Low));
        var bound = ((Interval)(upper ? Math.BitIncrement(root) : Math.Max(0, Math.BitDecrement(root))) * scale);
        return upper ? bound.High : Math.Max(0, bound.Low);
    }
}
