// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/eval/ray_tensor.rs::{prove_with, Search, curve_value, blend}.

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private readonly record struct TileProof(BrepRayFaceOutcome Outcome, UvPoint Uv = default, I Depth = default);

    private static class TensorTile
    {
        private const int MaximumDepth = 24;
        private const int Refinements = 8;
        private const double RefinementWidth = 1e-12;
        // At most two 1 KiB nets per recursive split. A degree-(16,16) pair exceeds 36 KiB.
        private const int StackControlLimit = 16;

        internal static TileProof Prove(PlaneChart chart, Point3d origin, Vector3d direction, I depth, ref ulong work)
        {
            RequireWork(ref work, 68);
            var (a, b, c, d) = chart.Corners();
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite || !d.IsFinite)
                return default;
            var ray = Projection.Create(direction);
            var from = WeightedOrigin(origin, I.Point(1));
            var denominator = I.Point(1).Scale(ray.Dominant);
            Span<Control> points = stackalloc Control[4]
            {
                ray.Project(a - from, denominator), ray.Project(b - from, denominator),
                ray.Project(c - from, denominator), ray.Project(d - from, denominator),
            };
            return Visit(new(points, 2, 2), new(I.Unit, I.Unit), depth, 0, ref work);
        }

        // The caller has charged the span copy and validated the ray and the homogeneous controls.
        internal static TileProof Prove(ReadOnlySpan<TensorControl> controls, int degreeU, int degreeV,
            Point3d origin, Vector3d direction, I depth, ref ulong work)
        {
            if (degreeU is < 1 or > MaximumTensorDegree || degreeV is < 1 or > MaximumTensorDegree ||
                controls.Length != (degreeU + 1) * (degreeV + 1))
                return default;
            RequireWork(ref work, (ulong)(17 * controls.Length));
            var ray = Projection.Create(direction);
            Span<Control> points = controls.Length <= StackControlLimit
                ? stackalloc Control[controls.Length] : new Control[controls.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var weight = controls[i].Weight;
                var shifted = controls[i].Numerator - WeightedOrigin(origin, weight);
                points[i] = ray.Project(shifted, weight.Scale(ray.Dominant));
            }
            return Visit(new(points, degreeU + 1, degreeV + 1), new(I.Unit, I.Unit), depth, 0, ref work);
        }

        private static EnclosedPoint WeightedOrigin(Point3d origin, I weight) =>
            new(weight.Scale(origin.X), weight.Scale(origin.Y), weight.Scale(origin.Z));

        private readonly record struct Projection(int Axis, int X, int Y, double Dominant, double Dx, double Dy)
        {
            internal static Projection Create(Vector3d direction)
            {
                var ray = EnclosedPoint.At(direction);
                var axis = 0;
                for (var i = 1; i < 3; i++)
                    if (ray[i].Magnitude >= ray[axis].Magnitude)
                        axis = i;
                var x = (axis + 1) % 3;
                var y = (axis + 2) % 3;
                return new(axis, x, y, ray[axis].Low, ray[x].Low, ray[y].Low);
            }

            internal Control Project(EnclosedPoint shifted, I denominator)
            {
                var numerator = shifted[Axis];
                return new(shifted[X].Scale(Dominant) - numerator.Scale(Dx),
                    shifted[Y].Scale(Dominant) - numerator.Scale(Dy), numerator, denominator);
            }
        }

        private static TileProof Visit(Tile net, UvPoint uv, I segment, int depth, ref ulong work)
        {
            var points = net.Controls;
            RequireWork(ref work, (ulong)(6 * points.Length));
            var a = points[0].First;
            var b = points[0].Second;
            var t = points[0].Depth;
            foreach (ref readonly var point in points[1..])
            {
                a = a.Hull(point.First);
                b = b.Hull(point.Second);
                // The depth lies in the hull of the individual control quotients.
                t = t.Hull(point.Depth);
            }
            if (!a.ContainsZero || !b.ContainsZero || !t.Overlaps(segment))
                return new(BrepRayFaceOutcome.Miss);
            if (!a.IsFinite || !b.IsFinite || !t.IsFinite || a.IsZero || b.IsZero)
                return default;

            var root = FindRoot(net, ref work);
            if (root.Outcome == BrepRayFaceOutcome.Miss)
                return new(BrepRayFaceOutcome.Miss);
            if (root.Outcome == BrepRayFaceOutcome.Unique)
            {
                var point = Evaluate(net, root.Uv, ref work);
                if (t.Intersect(point.Depth) is not { } enclosure)
                    return default;
                if (!enclosure.Overlaps(segment))
                    return new(BrepRayFaceOutcome.Miss);
                if (!(segment.Low < enclosure.Low && enclosure.High < segment.High))
                    return default;
                return new(BrepRayFaceOutcome.Unique,
                    new(I.Point(uv.U.Low) + root.Uv.U.Scale(uv.U.High - uv.U.Low),
                        I.Point(uv.V.Low) + root.Uv.V.Scale(uv.V.High - uv.V.Low)), enclosure);
            }
            if (depth >= MaximumDepth)
                return default;

            // Alternating dyadic splits guarantee the two closed children cover
            // the complete parent, and a strict interior witness is never shared.
            var alongU = depth % 2 == 0;
            var count = alongU ? net.Columns : net.Rows;
            RequireWork(ref work, (ulong)(8 * points.Length * count));
            Span<Control> halves = points.Length <= StackControlLimit
                ? stackalloc Control[2 * points.Length] : new Control[2 * points.Length];
            var left = halves[..points.Length];
            var right = halves[points.Length..];
            Split(net, alongU, left, right);
            UvPoint first, second;
            if (alongU)
            {
                var middle = uv.U.Midpoint;
                first = uv with { U = new(uv.U.Low, middle) };
                second = uv with { U = new(middle, uv.U.High) };
            }
            else
            {
                var middle = uv.V.Midpoint;
                first = uv with { V = new(uv.V.Low, middle) };
                second = uv with { V = new(middle, uv.V.High) };
            }

            var firstProof = Visit(new(left, net.Columns, net.Rows), first, segment, depth + 1, ref work);
            if (firstProof.Outcome == BrepRayFaceOutcome.Unresolved)
                return firstProof;
            var secondProof = Visit(new(right, net.Columns, net.Rows), second, segment, depth + 1, ref work);
            if (firstProof.Outcome == BrepRayFaceOutcome.Miss)
                return secondProof;
            return secondProof.Outcome == BrepRayFaceOutcome.Miss ? firstProof : default;
        }

        private static void Split(Tile net, bool alongU, Span<Control> left, Span<Control> right)
        {
            var count = alongU ? net.Columns : net.Rows;
            var lines = alongU ? net.Rows : net.Columns;
            var stride = alongU ? 1 : net.Columns;
            Span<Control> row = stackalloc Control[count];
            for (var line = 0; line < lines; line++)
            {
                var start = alongU ? line * net.Columns : line;
                for (var i = 0; i < count; i++)
                    row[i] = net.Controls[start + i * stride];
                left[start] = row[0];
                right[start + (count - 1) * stride] = row[^1];
                for (var n = count; n > 1; n--)
                {
                    Blend(row[..n], I.Half);
                    left[start + (count - n + 1) * stride] = row[0];
                    right[start + (n - 2) * stride] = row[n - 2];
                }
            }
        }

        private static TileProof FindRoot(Tile net, ref ulong work)
        {
            RequireWork(ref work, (ulong)(12 * net.Controls.Length));
            var derivative = DerivativeBounds(net);
            if (!derivative.TryInvert(out var preconditioner))
                return default;

            var midpoint = new UvPoint(I.Half, I.Half);
            var value = Evaluate(net, midpoint, ref work);
            RequireWork(ref work, 32);
            var firstMap = FixedPoint.Create(preconditioner, derivative, value, new(.5, .5));
            var centered = new I(-.5, .5);
            var enclosure = firstMap.Image(new(centered, centered));
            if (!enclosure.U.Overlaps(I.Unit) || !enclosure.V.Overlaps(I.Unit))
                return new(BrepRayFaceOutcome.Miss);
            if (!firstMap.Contracts || !StrictlyInterior(enclosure.U) || !StrictlyInterior(enclosure.V))
                return default;

            for (var i = 0; i < Refinements; i++)
            {
                if (enclosure.U.High - enclosure.U.Low <= RefinementWidth && enclosure.V.High - enclosure.V.Low <= RefinementWidth)
                    break;
                var center = new Point2d(enclosure.U.ClampedMidpoint, enclosure.V.ClampedMidpoint);
                var centerUv = new UvPoint(I.Point(center.X), I.Point(center.Y));
                value = Evaluate(net, centerUv, ref work);
                var localDerivative = DerivativeAt(net, enclosure, ref work);
                RequireWork(ref work, 32);
                var inverse = localDerivative.TryInvert(out var local) ? local : preconditioner;
                var localMap = FixedPoint.Create(inverse, localDerivative, value, center);
                var firstNext = firstMap.Image(new(enclosure.U - I.Half, enclosure.V - I.Half));
                var localNext = localMap.Image(new(enclosure.U - centerUv.U, enclosure.V - centerUv.V));
                if (firstNext.U.Intersect(localNext.U) is not { } u || firstNext.V.Intersect(localNext.V) is not { } v ||
                    enclosure.U.Intersect(u) is not { } refinedU || enclosure.V.Intersect(v) is not { } refinedV)
                    return default;
                var next = new UvPoint(refinedU, refinedV);
                if (next == enclosure)
                    break;
                enclosure = next;
            }
            return new(BrepRayFaceOutcome.Unique, enclosure);

            static bool StrictlyInterior(I value) => 0 < value.Low && value.High < 1;
        }

        private static Control Evaluate(Tile net, UvPoint uv, ref ulong work)
        {
            var points = net.Controls;
            if (points.Length != 4)
                return EvaluateRows(net, uv, 0, ref work);
            // Keep the common bilinear case free of scratch rows.
            var first = LinearValue(points[0], points[1], uv.U, ref work);
            var second = LinearValue(points[2], points[3], uv.U, ref work);
            return LinearValue(first, second, uv.V, ref work);
        }

        private static Control LinearValue(Control first, Control second, I fraction, ref ulong work)
        {
            RequireWork(ref work, fraction.Low == fraction.High ? 32UL : 64UL);
            return first.Blend(second, fraction);
        }

        // A zero stride evaluates the original net. For a partial derivative, each row is
        // rebuilt from scaled forward differences along U (stride 1) or V (stride Columns).
        private static Control EvaluateRows(Tile net, UvPoint uv, int derivativeStride, ref ulong work)
        {
            var (columns, rows, degree) = net.Shape(derivativeStride);
            Span<Control> row = stackalloc Control[columns];
            Span<Control> column = stackalloc Control[rows];
            for (var v = 0; v < rows; v++)
            {
                var start = v * net.Columns;
                if (derivativeStride == 0)
                    net.Controls.Slice(start, columns).CopyTo(row);
                else
                    for (var u = 0; u < columns; u++)
                        row[u] = Difference(net.Controls, start + u, derivativeStride, degree);
                column[v] = CurveValue(row, uv.U, ref work);
            }
            return CurveValue(column, uv.V, ref work);
        }

        private static Control CurveValue(Span<Control> row, I fraction, ref ulong work)
        {
            // Charge each curve as a unit, preserving the remaining budget on a failed debit.
            var endpoints = fraction.Low == fraction.High ? 1 : 2;
            RequireWork(ref work, (ulong)(16 * endpoints * row.Length * (row.Length - 1)));
            for (var n = row.Length; n > 1; n--)
                Blend(row[..n], fraction);
            return row[0];
        }

        private static void Blend(Span<Control> row, I fraction)
        {
            for (var i = 1; i < row.Length; i++)
                row[i - 1] = row[i - 1].Blend(row[i], fraction);
        }

        private static Jacobian DerivativeBounds(Tile net)
        {
            var du = PartialBounds(net, 1);
            var dv = PartialBounds(net, net.Columns);
            return new(du.U, dv.U, du.V, dv.V);
        }

        private static UvPoint PartialBounds(Tile net, int stride)
        {
            var (columns, rows, degree) = net.Shape(stride);
            var first = Difference(net.Controls, 0, stride, degree);
            var bounds = new UvPoint(first.First, first.Second);
            for (var v = 0; v < rows; v++)
                for (var u = v == 0 ? 1 : 0; u < columns; u++)
                {
                    var delta = Difference(net.Controls, v * net.Columns + u, stride, degree);
                    bounds = bounds.Hull(new(delta.First, delta.Second));
                }
            return bounds;
        }

        private static Control Difference(ReadOnlySpan<Control> points, int start, int stride, int degree)
        {
            ref readonly var a = ref points[start];
            ref readonly var b = ref points[start + stride];
            return new((b.First - a.First).Scale(degree), (b.Second - a.Second).Scale(degree), default, default);
        }

        private static Jacobian DerivativeAt(Tile net, UvPoint uv, ref ulong work)
        {
            var points = net.Controls;
            RequireWork(ref work, (ulong)(8 * points.Length));
            var du = points.Length == 4
                ? LinearValue(Difference(points, 0, 1, 1), Difference(points, 2, 1, 1), uv.V, ref work)
                : EvaluateRows(net, uv, 1, ref work);
            var dv = points.Length == 4
                ? LinearValue(Difference(points, 0, 2, 1), Difference(points, 1, 2, 1), uv.U, ref work)
                : EvaluateRows(net, uv, net.Columns, ref work);
            return new(du.First, dv.First, du.Second, dv.Second);
        }

        private readonly ref struct Tile(ReadOnlySpan<Control> controls, int columns, int rows)
        {
            internal ReadOnlySpan<Control> Controls { get; } = controls;
            internal int Columns { get; } = columns;
            internal int Rows { get; } = rows;

            internal (int Columns, int Rows, int Degree) Shape(int derivativeStride) => derivativeStride switch
            {
                0 => (Columns, Rows, 0),
                1 => (Columns - 1, Rows, Columns - 1),
                _ => (Columns, Rows - 1, Rows - 1),
            };
        }

        private readonly record struct Control(I First, I Second, I DepthNumerator, I DepthDenominator)
        {
            internal I Depth => DepthNumerator / DepthDenominator;
            internal Control Blend(Control other, I fraction) =>
                new(First.Blend(other.First, fraction), Second.Blend(other.Second, fraction),
                    DepthNumerator.Blend(other.DepthNumerator, fraction), DepthDenominator.Blend(other.DepthDenominator, fraction));
        }

        private readonly record struct Inverse(double A, double B, double C, double D);

        private readonly record struct Jacobian(I A, I B, I C, I D)
        {
            internal bool TryInvert(out Inverse inverse)
            {
                inverse = default;
                var a = A.Midpoint;
                var b = B.Midpoint;
                var c = C.Midpoint;
                var d = D.Midpoint;
                var determinant = a * d - b * c;
                if (!double.IsFinite(determinant) || determinant == 0)
                    return false;
                inverse = new(d / determinant, -b / determinant, -c / determinant, a / determinant);
                return double.IsFinite(inverse.A) && double.IsFinite(inverse.B) &&
                    double.IsFinite(inverse.C) && double.IsFinite(inverse.D);
            }
        }

        private readonly record struct FixedPoint(UvPoint Offset, Jacobian Error)
        {
            internal bool Contracts => Math.BitIncrement(Error.A.Magnitude + Error.B.Magnitude) < 1 &&
                Math.BitIncrement(Error.C.Magnitude + Error.D.Magnitude) < 1;

            internal static FixedPoint Create(Inverse inverse, Jacobian derivative, Control value, Point2d center)
            {
                var offset = new UvPoint(I.Point(center.X) - (value.First.Scale(inverse.A) + value.Second.Scale(inverse.B)),
                    I.Point(center.Y) - (value.First.Scale(inverse.C) + value.Second.Scale(inverse.D)));
                return new(offset, new(
                    I.Point(1) - (derivative.A.Scale(inverse.A) + derivative.C.Scale(inverse.B)),
                    default(I) - (derivative.B.Scale(inverse.A) + derivative.D.Scale(inverse.B)),
                    default(I) - (derivative.A.Scale(inverse.C) + derivative.C.Scale(inverse.D)),
                    I.Point(1) - (derivative.B.Scale(inverse.C) + derivative.D.Scale(inverse.D))));
            }

            internal UvPoint Image(UvPoint delta) =>
                new(Offset.U + (Error.A * delta.U + Error.B * delta.V),
                    Offset.V + (Error.C * delta.U + Error.D * delta.V));
        }
    }
}
