// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the degree-(1,1) restriction of solidcore-kernel/src/eval/ray_tensor.rs.

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private readonly record struct TileProof(BrepRayFaceOutcome Outcome, UvPoint Uv = default, I Depth = default);

    private static class PlaneTile
    {
        private const int MaximumDepth = 24;
        private const int Refinements = 8;
        private const double RefinementWidth = 1e-12;

        internal static TileProof Prove(PlaneChart chart, Point3d origin, Vector3d direction, I depth, ref ulong work)
        {
            RequireWork(ref work, 68);
            var ray = EnclosedPoint.At(direction);
            var weight = I.Point(1);
            var from = new EnclosedPoint(weight.Scale(origin.X), weight.Scale(origin.Y), weight.Scale(origin.Z));
            var axis = 0;
            for (var i = 1; i < 3; i++)
                if (ray[i].Magnitude >= ray[axis].Magnitude)
                    axis = i;
            var dominant = ray[axis].Low;
            var x = (axis + 1) % 3;
            var y = (axis + 2) % 3;
            var (a, b, c, d) = chart.Corners();
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite || !d.IsFinite)
                return default;
            return Visit(new(Project(a), Project(b), Project(c), Project(d)), new(I.Unit, I.Unit), depth, 0, ref work);

            Control Project(EnclosedPoint point)
            {
                var shifted = point - from;
                var numerator = shifted[axis];
                return new(shifted[x].Scale(dominant) - numerator.Scale(ray[x].Low),
                    shifted[y].Scale(dominant) - numerator.Scale(ray[y].Low),
                    numerator, I.Point(1).Scale(dominant));
            }
        }

        private static TileProof Visit(Tile net, UvPoint uv, I segment, int depth, ref ulong work)
        {
            RequireWork(ref work, 24);
            var a = net.A.First.Hull(net.B.First).Hull(net.C.First).Hull(net.D.First);
            var b = net.A.Second.Hull(net.B.Second).Hull(net.C.Second).Hull(net.D.Second);
            var t = net.A.Depth.Hull(net.B.Depth).Hull(net.C.Depth).Hull(net.D.Depth);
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

            RequireWork(ref work, 64);
            // Alternating dyadic splits guarantee the two closed children cover
            // the complete parent, and a strict interior witness is never shared.
            Tile left, right;
            UvPoint first, second;
            if (depth % 2 == 0)
            {
                var low = net.A.Blend(net.B, I.Half);
                var high = net.C.Blend(net.D, I.Half);
                left = new(net.A, low, net.C, high);
                right = new(low, net.B, high, net.D);
                var middle = uv.U.Midpoint;
                first = uv with { U = new(uv.U.Low, middle) };
                second = uv with { U = new(middle, uv.U.High) };
            }
            else
            {
                var low = net.A.Blend(net.C, I.Half);
                var high = net.B.Blend(net.D, I.Half);
                left = new(net.A, net.B, low, high);
                right = new(low, high, net.C, net.D);
                var middle = uv.V.Midpoint;
                first = uv with { V = new(uv.V.Low, middle) };
                second = uv with { V = new(middle, uv.V.High) };
            }

            var firstProof = Visit(left, first, segment, depth + 1, ref work);
            if (firstProof.Outcome == BrepRayFaceOutcome.Unresolved)
                return firstProof;
            var secondProof = Visit(right, second, segment, depth + 1, ref work);
            if (firstProof.Outcome == BrepRayFaceOutcome.Miss)
                return secondProof;
            return secondProof.Outcome == BrepRayFaceOutcome.Miss ? firstProof : default;
        }

        private static TileProof FindRoot(Tile net, ref ulong work)
        {
            RequireWork(ref work, 48);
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
            var first = Blend(net.A, net.B, uv.U, ref work);
            var second = Blend(net.C, net.D, uv.U, ref work);
            return Blend(first, second, uv.V, ref work);
        }

        private static Control Blend(Control first, Control second, I fraction, ref ulong work)
        {
            RequireWork(ref work, fraction.Low == fraction.High ? 32UL : 64UL);
            return first.Blend(second, fraction);
        }

        private static Jacobian DerivativeBounds(Tile net)
        {
            var du = (net.B - net.A).Hull(net.D - net.C);
            var dv = (net.C - net.A).Hull(net.D - net.B);
            return new(du.First, dv.First, du.Second, dv.Second);
        }

        private static Jacobian DerivativeAt(Tile net, UvPoint uv, ref ulong work)
        {
            RequireWork(ref work, 32);
            var du = Blend(net.B - net.A, net.D - net.C, uv.V, ref work);
            var dv = Blend(net.C - net.A, net.D - net.B, uv.U, ref work);
            return new(du.First, dv.First, du.Second, dv.Second);
        }

        private readonly record struct Tile(Control A, Control B, Control C, Control D);

        private readonly record struct Control(I First, I Second, I DepthNumerator, I DepthDenominator)
        {
            internal I Depth => DepthNumerator / DepthDenominator;
            public static Control operator -(Control a, Control b) =>
                new(a.First - b.First, a.Second - b.Second, a.DepthNumerator - b.DepthNumerator, a.DepthDenominator - b.DepthDenominator);
            internal Control Hull(Control other) =>
                new(First.Hull(other.First), Second.Hull(other.Second),
                    DepthNumerator.Hull(other.DepthNumerator), DepthDenominator.Hull(other.DepthDenominator));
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
