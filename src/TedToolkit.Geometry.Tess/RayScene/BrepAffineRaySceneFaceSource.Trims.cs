// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Trim::prepare and trim_spline in solidcore-tess/src/ray/face.rs,
// and trim_parity_through in solidcore-kernel/src/eval/ray_spline.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private readonly record struct TrimEnd(int Vertex, TensorControl Point, double Zone);

    private static UvPoint ProjectTrim(TensorControl point) =>
        new(point.Numerator.X / point.Weight, point.Numerator.Y / point.Weight);

    // Equal Cartesian quotients or overlapping enclosures do not establish an exact join.
    private static bool SameTrimEndpoint(TensorControl a, TensorControl b) =>
        a == b && a.Numerator.X.Low == a.Numerator.X.High && a.Numerator.Y.Low == a.Numerator.Y.High &&
        a.Weight.Low == a.Weight.High;

    private static BrepRayFaceStatus ReadTrim(BrepRecord record, TrimRecord trim, ref ulong work, out TrimEnd start,
        out TrimEnd end, out TrimPiece[] pieces)
    {
        start = default;
        end = default;
        pieces = [];
        RequireWork(ref work, 1);
        if (trim is not { Edge: { } index, SingularVertex: null } || (uint)index >= (uint)record.Edges.Length ||
            record.Edges[index] is not { StartVertex: { } first, EndVertex: { } last } edge ||
            (uint)first >= (uint)record.Vertices.Length || (uint)last >= (uint)record.Vertices.Length ||
            !double.IsFinite(edge.Start) || !double.IsFinite(edge.End) || !(edge.Start < edge.End))
            return BrepRayFaceStatus.Refused;

        var status = trim.ParameterCurve switch
        {
            SplineCurve2dRecord uv => ReadTrimSpline(uv.Controls, uv.Knots, uv.Degree,
                static p => new(new(p.X, p.Y, 0), 1), edge, trim, ref work, out pieces),
            HomogeneousSplineCurve2dRecord uv => ReadTrimSpline(uv.Controls, uv.Knots, uv.Degree,
                static p => new(new(p.Numerator.X, p.Numerator.Y, 0), p.Weight), edge, trim, ref work, out pieces),
            SplineCurveRecord { Weights.IsDefaultOrEmpty: true } curve => ReadTrimSpline(curve.Controls, curve.Knots,
                curve.Degree, static p => new(p, 1), edge, trim, ref work, out pieces),
            HomogeneousSplineCurveRecord curve => ReadTrimSpline(curve.Controls, curve.Knots, curve.Degree,
                static p => p, edge, trim, ref work, out pieces),
            SegmentRecord segment => ReadTrimSpline<Coordinate3>([segment.Start, segment.End], [0, 0, 1, 1], 1,
                static p => new(p, 1), edge, trim, ref work, out pieces),
            _ => BrepRayFaceStatus.Refused,
        };
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        start = new(trim.IsReversed ? last : first, pieces[0].Controls[0], edge.Tolerance);
        end = new(trim.IsReversed ? first : last, pieces[^1].Controls[^1], edge.Tolerance);
        return BrepRayFaceStatus.Qualified;
    }

    private static BrepRayFaceStatus ReadTrimSpline<T>(ImmutableArray<T> controls, ImmutableArray<double> knots, int degree,
        Func<T, HomogeneousCoordinate3> read, EdgeRecord edge, TrimRecord trim, ref ulong work, out TrimPiece[] pieces)
    {
        pieces = [];
        if (controls.IsDefaultOrEmpty || knots.IsDefault || controls.Length > MaximumTensorControls ||
            degree != knots.Length - controls.Length - 1)
            return BrepRayFaceStatus.Refused;
        var status = ReadTensorAxis(knots.AsSpan(), controls.Length, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;

        // ray_spline::clamp_trim_range uses absolute edge parameters. A native pcurve is
        // constant beyond either end knot, so only the overlap contributes to winding.
        var start = Math.Clamp(edge.Start, knots[0], knots[^1]);
        var end = Math.Clamp(edge.End, knots[0], knots[^1]);
        RequireWork(ref work, (ulong)controls.Length * 4);
        var range = trim.ParameterInterval ?? new TrimIntervalRecord(knots[0], knots[^1]);
        // Match the record reader's roundoff allowance on implicit domains. An explicit
        // portable window still has to select precisely the portion being certified.
        if ((start != range.Start || end != range.End) &&
            (trim.ParameterInterval.HasValue || !BrepRecord.TrimIntervalMatchesEdge(range, edge)))
            return BrepRayFaceStatus.Refused;
        var grid = new TensorGrid(new TensorControl[controls.Length], controls.Length);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = read(controls[i]);
            var numerator = EnclosedPoint.At(control.Numerator);
            if (!numerator.IsFinite || !numerator.Z.IsZero || !(control.Weight > 0) || !double.IsNormal(control.Weight))
                return BrepRayFaceStatus.Refused;
            grid.Controls[i] = new(numerator, I.Point(control.Weight));
        }
        status = grid.ReadSpans(knots.AsSpan(), degree, start, end, alongU: true, ref work, out var spans);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        pieces = new TrimPiece[spans.Length];
        for (var i = 0; i < spans.Length; i++)
        {
            RequireWork(ref work, (ulong)degree + 1);
            var piece = grid.Controls.AsSpan(spans[i].Start, degree + 1).ToArray();
            if (trim.IsReversed)
                Array.Reverse(piece);
            pieces[trim.IsReversed ? spans.Length - 1 - i : i] = new(piece);
        }
        return BrepRayFaceStatus.Qualified;
    }

    private readonly record struct TrimPiece(TensorControl[] Controls)
    {
        internal bool? Parity(UvPoint query, Point2d at, int axis, int levels, ref ulong work) =>
            Parity(Controls, query, at, axis, levels, ref work);

        private static bool? Parity(ReadOnlySpan<TensorControl> controls, UvPoint query, Point2d at, int axis,
            int levels, ref ulong work)
        {
            RequireWork(ref work, (ulong)controls.Length * 8);
            var start = ProjectTrim(controls[0]);
            var bounds = start;
            foreach (ref readonly var point in controls[1..])
                bounds = bounds.Hull(ProjectTrim(point));
            if (!bounds.IsFinite)
                return null;
            if (!bounds.Overlaps(query))
            {
                var bx = axis == 0 ? bounds.U : bounds.V;
                var by = axis == 0 ? bounds.V : bounds.U;
                var ax = axis == 0 ? at.X : at.Y;
                var ay = axis == 0 ? at.Y : at.X;
                if (bx.High < ax || by.High <= ay || by.Low > ay)
                    return false;
                // The entire positive-weight path is to the right. Its endpoints determine
                // the crossing parity even if the curve crosses the scan line more than once.
                var end = ProjectTrim(controls[^1]);
                if (bx.Low > ax &&
                    Above(axis == 0 ? start.V : start.U, ay) is { } a &&
                    Above(axis == 0 ? end.V : end.U, ay) is { } b)
                    return a != b;
            }
            if (levels == 0)
                return null;
            var count = controls.Length;
            RequireWork(ref work, (ulong)(8 * count * count));
            // De Casteljau in place. The final row holds the right half in forward order.
            Span<TensorControl> left = stackalloc TensorControl[count];
            Span<TensorControl> right = stackalloc TensorControl[count];
            controls.CopyTo(right);
            left[0] = right[0];
            for (var level = 1; level < count; level++)
            {
                for (var i = 0; i < count - level; i++)
                    right[i] = right[i].Blend(right[i + 1], I.Half);
                left[level] = right[0];
            }
            if (Parity(left, query, at, axis, levels - 1, ref work) is not { } first)
                return null;
            return Parity(right, query, at, axis, levels - 1, ref work) is { } second ? first ^ second : null;

            static bool? Above(I range, double ordinate) =>
                range.Low > ordinate ? true : range.High <= ordinate ? false : null;
        }
    }
}
