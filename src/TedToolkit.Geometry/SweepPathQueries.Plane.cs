// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/path_plane.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Represents a directed piece and the geometric data used to test its path plane.</summary>
public readonly struct SweepPathPlanePiece
{
    private enum PieceKind
    {
        Unknown,
        Line,
        Arc,
        Bezier,
    }

    private readonly PieceKind _kind;
    private readonly Vector3d[]? _directions;
    private readonly Point3d[]? _controls;
    private readonly Point3d _start;
    private readonly Vector3d _axis;

    private SweepPathPlanePiece(PieceKind kind, Vector3d[] directions, Point3d[]? controls = null,
        Point3d start = default, Vector3d axis = default)
    {
        _kind = kind;
        _directions = directions;
        _controls = controls;
        _start = start;
        _axis = axis;
    }

    /// <summary>Creates a linear piece whose directions are tested against the plane.</summary>
    /// <param name="directions">Unit travel directions in order, usually the two endpoint tangents.</param>
    /// <returns>A piece holding a copy of the directions.</returns>
    public static SweepPathPlanePiece FromLine(ReadOnlySpan<Vector3d> directions) => new(PieceKind.Line, directions.ToArray());

    /// <summary>Creates a circular piece whose axis is tested against the plane normal.</summary>
    /// <param name="axis">The oriented axis. Its length need not be one.</param>
    /// <param name="directions">Unit travel directions in order, usually the two endpoint tangents.</param>
    /// <returns>A piece holding the axis and a copy of the directions.</returns>
    public static SweepPathPlanePiece FromArc(Vector3d axis, ReadOnlySpan<Vector3d> directions) =>
        new(PieceKind.Arc, directions.ToArray(), axis: axis);

    /// <summary>Creates a free-form piece checked against all of its Euclidean Bézier controls.</summary>
    /// <param name="start">The start point of the span.</param>
    /// <param name="controlPoints">The Euclidean controls of a polynomial or positive-weight rational span.</param>
    /// <param name="directions">Unit travel directions in order, used to propose a plane normal.</param>
    /// <returns>A piece holding copies of the controls and directions.</returns>
    public static SweepPathPlanePiece FromBezier(Point3d start, ReadOnlySpan<Point3d> controlPoints, ReadOnlySpan<Vector3d> directions) =>
        new(PieceKind.Bezier, directions.ToArray(), controlPoints.ToArray(), start);

    internal ReadOnlySpan<Vector3d> Directions => _directions;

    internal bool TryGetArcAxis(out Vector3d axis)
    {
        axis = default;
        return _kind == PieceKind.Arc && SweepPathQueries.TryNormalizePlaneDirection(_axis, out axis);
    }

    internal bool Fits(Vector3d normal, double sine)
    {
        switch (_kind)
        {
            case PieceKind.Line:
                foreach (var direction in Directions)
                    if (!(Math.Abs(direction.Dot(normal)) <= sine))
                        return false;
                return !Directions.IsEmpty;
            case PieceKind.Arc:
                return TryGetArcAxis(out var axis) && axis.Cross(normal).Length <= sine;
            case PieceKind.Bezier:
                if (Directions.IsEmpty || _controls is not { Length: > 0 })
                    return false;
                foreach (var point in _controls)
                {
                    var offset = point.OffsetFrom(_start);
                    var length = offset.Length;
                    if (!(double.IsFinite(length) && Math.Abs(offset.Dot(normal)) <= sine * length))
                        return false;
                }
                return true;
            default:
                return false;
        }
    }
}

public static partial class SweepPathQueries
{
    private const double PlaneDirectionMinimum = 1e-9;

    /// <summary>Gets a unit normal shared by all directed path pieces within an angular tolerance.</summary>
    /// <param name="pieces">The directed pieces in traversal order.</param>
    /// <param name="normal">The first arc's axis, the first turn's normal or a normal to a straight path.</param>
    /// <param name="angleTolerance">The allowed departure in radians, from zero through π/2.</param>
    /// <returns>False when a piece cannot establish or share the candidate direction.</returns>
    /// <remarks>The comparisons concern directions. Check endpoint gaps separately for a connected path.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The angular tolerance is outside the finite supported range.</exception>
    public static bool TryFitPlaneNormal(ReadOnlySpan<SweepPathPlanePiece> pieces, out Vector3d normal,
        double angleTolerance = 1e-6)
    {
        ValidatePathPlaneAngle(angleTolerance);
        return TryFitPlaneNormalCore(pieces, Math.Sin(angleTolerance), out normal);
    }

    /// <summary>Gets a shared plane normal for a path of bounded curves.</summary>
    /// <param name="path">The directed curves in traversal order. Composite pieces retain their traversal direction.</param>
    /// <param name="normal">The first arc's axis, the first turn's normal or a normal to a straight path.</param>
    /// <param name="angleTolerance">The allowed departure in radians, from zero through π/2.</param>
    /// <returns>False when the path has no direction, cannot be represented by the supported pieces, or fails an angular check.</returns>
    /// <remarks>Free-form spans are checked using their Bézier controls. Check endpoint gaps separately for a connected path.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The angular tolerance is outside the finite supported range.</exception>
    public static bool TryGetPlaneNormal(ReadOnlySpan<ICurve3d> path, out Vector3d normal, double angleTolerance = 1e-6)
    {
        ValidatePathPlaneAngle(angleTolerance);
        normal = default;
        var pieces = new List<SweepPathPlanePiece>();
        var pending = new Stack<PlanePathSlice>();
        foreach (var curve in path)
        {
            if (curve is null || !(double.IsFinite(curve.DomainStart) && double.IsFinite(curve.DomainEnd) &&
                curve.DomainStart < curve.DomainEnd))
                return false;
            pending.Push(new(curve, new(curve.DomainStart, curve.DomainEnd), false));
            while (pending.TryPop(out var slice))
                if (!AppendPlanePieces(slice, pieces, pending))
                    return false;
        }
        return TryFitPlaneNormalCore(CollectionsMarshal.AsSpan(pieces), Math.Sin(angleTolerance), out normal);
    }

    private static bool TryFitPlaneNormalCore(ReadOnlySpan<SweepPathPlanePiece> pieces, double sine, out Vector3d normal)
    {
        normal = default;
        Vector3d? first = null, firstArc = null, firstTurn = null;
        foreach (var piece in pieces)
        {
            if (firstArc is null && piece.TryGetArcAxis(out var axis))
                firstArc = axis;
            foreach (var direction in piece.Directions)
            {
                // The application passes unit travel directions. Degenerate directions cannot propose a plane.
                if (!direction.IsFinite || !(direction.Length > PlaneDirectionMinimum))
                    return false;
                if (first is not { } initial)
                    first = direction;
                else if (firstTurn is null && firstArc is null)
                {
                    var cross = initial.Cross(direction);
                    if (cross.Length > sine && TryNormalizePlaneDirection(cross, out var turn))
                        firstTurn = turn;
                }
            }
        }
        if (first is not { } tangent)
            return false;
        var candidate = firstArc ?? firstTurn;
        if (candidate is null)
        {
            var other = Math.Abs(tangent.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            if (!TryNormalizePlaneDirection(tangent.Cross(other), out var straight))
                return false;
            candidate = straight;
        }
        foreach (var piece in pieces)
            if (!piece.Fits(candidate.Value, sine))
                return false;
        normal = candidate.Value;
        return true;
    }

    private static bool AppendPlanePieces(PlanePathSlice slice, List<SweepPathPlanePiece> pieces, Stack<PlanePathSlice> pending)
    {
        var (curve, range, reversed) = slice;
        switch (curve)
        {
            case BoundedUvCurve bounded:
                pending.Push(new(bounded.Source, range, reversed));
                return true;
            case NormalizedCurveSpan normalized:
                var (source, interval, invert) = normalized.ReadSourceWindow(range);
                if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
                    return false;
                pending.Push(new(source, interval, reversed != invert));
                return true;
            case MappedParameterCurve3d mapped:
                var sourceRange = new ParameterInterval(mapped.Map.ToSource(range.Min), mapped.Map.ToSource(range.Max));
                if (!(sourceRange.Length > 0 && double.IsFinite(sourceRange.Length)))
                    return false;
                pending.Push(new(mapped.Source, sourceRange, reversed != mapped.Map.Reversed));
                return true;
            case CompositeCurve3d composite:
                var children = composite.Segments;
                var used = false;
                for (var position = children.Length - 1; position >= 0; position--)
                {
                    var index = reversed ? children.Length - 1 - position : position;
                    if (!composite.TryGetSlice(index, range, out _, out var portion))
                        continue;
                    var child = children[index];
                    pending.Push(new(child.Curve, portion, reversed != child.Reversed));
                    used = true;
                }
                return used;
            case LineSegment3d or Line3d:
                var chord = curve.Evaluate(range.Max, SplineKnotSide.Left)
                    .OffsetFrom(curve.Evaluate(range.Min, SplineKnotSide.Right));
                if (!TryNormalizePlaneDirection(chord, out var lineDirection))
                    return false;
                if (reversed)
                    lineDirection = lineDirection.Scale(-1);
                pieces.Add(SweepPathPlanePiece.FromLine([lineDirection, lineDirection]));
                return true;
            case CircularArc3d or Circle3d:
                var start = curve.EvaluateJet(range.Min, SplineKnotSide.Right).FirstDerivative;
                var end = curve.EvaluateJet(range.Max, SplineKnotSide.Left).FirstDerivative;
                if (!TryNormalizePlaneDirection(start, out var a) || !TryNormalizePlaneDirection(end, out var b))
                    return false;
                Span<Vector3d> directions = reversed ? [b.Scale(-1), a.Scale(-1)] : [a, b];
                var axis = (curve is CircularArc3d arc ? arc.Circle : (Circle3d)curve).Frame.ZAxis;
                pieces.Add(SweepPathPlanePiece.FromArc(reversed ? axis.Scale(-1) : axis, directions));
                return true;
            default:
                if (!CertifiedCurveSegments.TryRead(curve, range, reversed, subdivisionDepth: 0, out var nets))
                    return false;
                foreach (var net in nets)
                    if (!AppendPlaneBezier(net, pieces))
                        return false;
                return true;
        }
    }

    private static bool AppendPlaneBezier(RoundedSplineControl[] net, List<SweepPathPlanePiece> pieces)
    {
        var controls = new Point3d[net.Length];
        for (var i = 0; i < net.Length; i++)
        {
            var point = net[i].Project();
            if (!point.IsFinite)
                return false;
            controls[i] = new(Middle(point.X), Middle(point.Y), Middle(point.Z));
        }
        // As in SolidCraft's path adapter, samples propose the direction only. The entire control net tests it.
        var span = CurveTaylorSpan.OnUnitInterval(net);
        Span<Vector3d> directions = stackalloc Vector3d[9];
        var count = 0;
        for (var i = 0; i <= 8; i++)
        {
            var t = i / 8d;
            if (!span.TryRead(t, t, out var jet))
                continue;
            var derivative = new Vector3d(Middle(jet.X[1]), Middle(jet.Y[1]), Middle(jet.Z[1]));
            if (TryNormalizePlaneDirection(derivative, out var unit))
                directions[count++] = unit;
        }
        if (count == 0)
            return false;
        pieces.Add(SweepPathPlanePiece.FromBezier(controls[0], controls, directions[..count]));
        return true;

        static double Middle(RoundedInterval value) => double.Lerp(value.Low, value.High, .5);
    }

    internal static bool TryNormalizePlaneDirection(Vector3d vector, out Vector3d unit)
    {
        unit = default;
        return vector.TryGetLengthAndDirection(out var length, out unit) &&
            double.IsFinite(length) && length > PlaneDirectionMinimum;
    }

    private static void ValidatePathPlaneAngle(double angleTolerance)
    {
        if (!(angleTolerance >= 0 && angleTolerance <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleTolerance));
    }

    private readonly record struct PlanePathSlice(ICurve3d Curve, ParameterInterval Range, bool Reversed);
}
