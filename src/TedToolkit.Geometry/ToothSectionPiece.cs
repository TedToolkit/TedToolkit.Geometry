// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the profile spline extraction in solidcore/src/teeth/fit.rs and section.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A piece of an authored tooth or tooth-space floor used to construct a planar profile.</summary>
/// <remarks>The section path can also use polynomial splines of degree up to 17.</remarks>
public readonly struct ToothSectionPiece
{
    private readonly ToothOutlinePiece? _outline;
    private readonly BSplineCurve2d? _spline;

    /// <summary>Uses the directed geometry and role of a tooth outline piece.</summary>
    public ToothSectionPiece(ToothOutlinePiece piece)
    {
        ArgumentNullException.ThrowIfNull(piece);
        (_outline, Role) = (piece, piece.Role);
    }

    /// <summary>Uses a planar polynomial spline with its assigned tooth role.</summary>
    public ToothSectionPiece(BSplineCurve2d spline, ToothOutlineRole role)
    {
        ArgumentNullException.ThrowIfNull(spline);
        (_spline, Role) = (spline, role);
    }

    /// <summary>Gets the role of this piece on its tooth outline.</summary>
    public ToothOutlineRole Role { get; }

    /// <summary>Converts this piece into planar profile segments and records shared Bézier endpoints.</summary>
    /// <param name="tolerance">The allowed model-space distance when reducing a high-degree spline.</param>
    public (ImmutableArray<PlanarProfileSegment> Segments, ImmutableArray<Point2d> Joints) GetProfileSegments(double tolerance)
    {
        var segments = new List<PlanarProfileSegment>();
        var joints = new List<Point2d>();
        Append(segments, joints, tolerance);
        return ([.. segments], [.. joints]);
    }

    internal ToothOutlinePiece.Arc? Arc => _outline as ToothOutlinePiece.Arc;

    internal void Append(List<PlanarProfileSegment> segments, List<Point2d> joints, double tolerance)
    {
        switch (_outline)
        {
            case ToothOutlinePiece.Line line:
                var d = line.End.OffsetFrom(line.Start);
                if (double.Hypot(d.X, d.Y) > 1e-12 * (1 + Math.Abs(line.Start.X) + Math.Abs(line.Start.Y)))
                    segments.Add(new ProfileLine(line.Start, line.End));
                return;
            case ToothOutlinePiece.Arc arc:
                if (arc.Radius > 1e-9 && Math.Abs(arc.Sweep) > 1e-12)
                    segments.Add(new ProfileArc(arc.Center, arc.Radius, arc.StartAngle, arc.Sweep));
                return;
            case ToothOutlinePiece.Spline spline:
                AppendSpline(spline.Curve.ToSpatialProfileCurve(), segments, joints, tolerance);
                return;
            case ToothOutlinePiece.Polyline:
                throw new ToothSectionException(ToothSectionRefusal.CurveNotFitted);
        }
        if (_spline is not { } authored)
            throw new ToothSectionException(ToothSectionRefusal.InvalidSpline);
        try
        {
            ToothSplineCurve.ValidateDomain(authored.Degree, authored.ControlPoints, authored.Knots, MaximumProfileSourceDegree);
            AppendSpline(LiftSpline(authored.Degree, authored.ControlPoints, authored.Knots), segments, joints, tolerance);
        }
        catch (ArgumentException error) when (error is not ArgumentOutOfRangeException)
        {
            throw new ToothSectionException(ToothSectionRefusal.InvalidSpline, inner: error);
        }
    }

    private const int MaximumProfileSourceDegree = 17;
    private const int MaximumProfilePieces = 4_096;

    internal static BSplineCurve LiftSpline(int degree, ReadOnlySpan<Point2d> controls, ReadOnlySpan<double> knots)
    {
        var points = new Point3d[controls.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(controls[i].X, controls[i].Y, 0);
        return BSplineCurve.CreateUnclamped(degree, points, knots);
    }

    private static void AppendSpline(BSplineCurve source, List<PlanarProfileSegment> segments, List<Point2d> joints, double tolerance)
    {
        ToothOutline.ValidateTolerance(tolerance);
        const int profileDegree = ToothSplineCurve.MaximumDegree;
        var reduce = source.Degree > profileDegree;
        if (reduce)
        {
            var size = 0d;
            foreach (var point in source.ControlPoints)
                size = Math.Max(size, point.MaximumMagnitude);
            if (!(tolerance >= 1e-12 * (1 + size)))
                throw new ToothSectionException(ToothSectionRefusal.ToleranceTooFine);
        }

        BSplineCurve[] spans;
        try { spans = source.GetBezierSpans(); }
        catch (ArithmeticException error) { throw new ToothSectionException(ToothSectionRefusal.InvalidSpline, inner: error); }
        if (!reduce)
        {
            var first = true;
            foreach (var controls in JoinBezierControls(spans))
            {
                if (!first)
                    joints.Add(ToPlanar(controls[0]));
                segments.Add(ToSegment(controls));
                first = false;
            }
            return;
        }

        // Keep each accepted piece on the represented source ends and certify its final controls.
        var pending = new Stack<BSplineCurve>(spans.Reverse());
        var count = 0;
        var lastBound = double.PositiveInfinity;
        Point3d? lastEnd = null;
        while (pending.TryPop(out var part))
        {
            if (++count > MaximumProfilePieces)
                throw new ToothSectionException(ToothSectionRefusal.UnprovedSpline, lastBound);
            if (TryLowerPart(part, lastEnd, tolerance, out var lowered, out lastBound))
            {
                if (lastEnd.HasValue)
                    joints.Add(ToPlanar(lowered[0]));
                lastEnd = lowered[^1];
                segments.Add(ToSegment(lowered));
                continue;
            }
            var middle = part.DomainStart + .5 * (part.DomainEnd - part.DomainStart);
            if (!(part.DomainStart < middle && middle < part.DomainEnd))
                throw new ToothSectionException(ToothSectionRefusal.UnprovedSpline, lastBound);
            try
            {
                var (before, after) = part.Split(middle);
                pending.Push(after);
                pending.Push(before);
            }
            catch (ArithmeticException error)
            {
                throw new ToothSectionException(ToothSectionRefusal.UnprovedSpline, lastBound, error);
            }
        }
    }

    internal static IEnumerable<Point3d[]> JoinBezierControls(BSplineCurve[] spans)
    {
        Point3d? last = null;
        foreach (var span in spans)
        {
            var controls = span.ControlPoints.ToArray();
            if (last is { } previous && WithinRounding(previous, controls[0]))
                controls[0] = previous;
            last = controls[^1];
            yield return controls;
        }
    }

    private static bool TryLowerPart(BSplineCurve source, Point3d? preceding, double tolerance, out Point3d[] controls, out double bound)
    {
        controls = [];
        bound = double.PositiveInfinity;
        try
        {
            var candidate = source;
            while (candidate.Degree > ToothSplineCurve.MaximumDegree)
            {
                if (candidate.CreateDegreeReductionCandidate() is not { } next)
                    return false;
                candidate = next;
            }
            controls = candidate.ControlPoints.ToArray();
            var first = source.ControlPoints[0];
            controls[0] = preceding is { } last && WithinRounding(last, first) ? last : first;
            controls[^1] = source.ControlPoints[^1];
            bound = source.GetCertifiedDeviationBound(new BSplineCurve(candidate.Degree, controls, candidate.Knots));
            return bound <= tolerance;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool WithinRounding(Point3d first, Point3d second) => Close(first.X, second.X) && Close(first.Y, second.Y);

    private static bool Close(double a, double b) => Math.Abs(a - b) <= 1e-12 * (1 + Math.Max(Math.Abs(a), Math.Abs(b)));

    private static Point2d ToPlanar(Point3d point) => new(point.X, point.Y);

    private static PlanarProfileSegment ToSegment(Point3d[] controls) => controls.Length switch
    {
        2 => new ProfileLine(ToPlanar(controls[0]), ToPlanar(controls[1])),
        3 => new ProfileConic(ToPlanar(controls[0]), ToPlanar(controls[1]), ToPlanar(controls[2]), 1),
        _ => new ProfileBezier([.. controls.Select(ToPlanar)]),
    };
}
