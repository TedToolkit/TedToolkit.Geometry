// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's intersect/surface_drop_lib/knot_lines.rs and p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private const double DropKnotDomainZero = 1.2e-8;
        private const double DropKnotSmoothCosine = 0.9998476951563913;
        private const double DropKnotDerivativeJump = 1e-6;

        private DropKnotLine[] _dropKnotLines = ReadDropKnotLines(surface, bounds);

        private readonly record struct DropKnotLine(bool AlongU, double Coordinate, double Roundoff)
        {
            public double Offset(Point2d uv) => (AlongU ? uv.X : uv.Y) - Coordinate;
            public Point2d Snap(Point2d uv) => AlongU ? new(Coordinate, uv.Y) : new(uv.X, Coordinate);
        }

        private static DropKnotLine[] ReadDropKnotLines(BSplineSurface surface, Bounds2d bounds)
        {
            var lines = new List<DropKnotLine>();
            Collect(surface.KnotsU, surface.DegreeU, bounds.U, alongU: true);
            Collect(surface.KnotsV, surface.DegreeV, bounds.V, alongU: false);
            return lines.ToArray();

            void Collect(ReadOnlySpan<double> knots, int degree, ParameterInterval inside, bool alongU)
            {
                var width = knots[^1] - knots[0];
                var zero = width * DropKnotDomainZero;
                for (var i = 0; i < knots.Length;)
                {
                    var knot = knots[i];
                    var next = i + 1;
                    while (next < knots.Length && knots[next] == knot)
                        next++;
                    if (next - i >= degree && knot > inside.Min + zero && knot < inside.Max - zero)
                        lines.Add(new(alongU, knot, 128 * DropRoundoff * Math.Max(width, Math.Abs(knot))));
                    i = next;
                }
            }
        }

        private Sample ReadKnotLimit(Sample sample, Point2d approach, SplineKnotSide side)
        {
            var uv = sample.Uv;
            var onLine = false;
            foreach (var line in _dropKnotLines)
            {
                if (Math.Abs(line.Offset(uv)) > line.Roundoff)
                    continue;
                var exact = line.Snap(uv);
                if (!TurnsAtDropKnot(line, exact))
                    continue;
                uv = exact;
                onLine = true;
            }
            if (!onLine)
                return sample;
            var limit = ReadProjection(sample.Parameter, curve.EvaluateJet(sample.Parameter, side), uv, approach);
            return limit.Accepted ? limit : sample;
        }

        private bool TurnsAtDropKnot(DropKnotLine line, Point2d uv)
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y,
                InDomainSide(uv.X, bounds.U), InDomainSide(uv.Y, bounds.V));
            var (leftPoint, leftDu, leftDv) = surface.EvaluateWithDerivatives(uv.X, uv.Y,
                line.AlongU ? SplineKnotSide.Left : InDomainSide(uv.X, bounds.U),
                line.AlongU ? InDomainSide(uv.Y, bounds.V) : SplineKnotSide.Left);
            var pointRoundoff = 128 * DropRoundoff * Math.Max(point.MaximumMagnitude, leftPoint.MaximumMagnitude);
            return leftPoint.OffsetFrom(point).Length <= pointRoundoff && (Jumps(du, leftDu) || Jumps(dv, leftDv)) &&
                TryNormal(du, dv, out var normal) && TryNormal(leftDu, leftDv, out var leftNormal) &&
                normal.Dot(leftNormal) >= DropKnotSmoothCosine;

            static bool Jumps(Vector3d a, Vector3d b) =>
                a.Subtract(b).Length > DropKnotDerivativeJump * Math.Max(a.Length, b.Length);

            static bool TryNormal(Vector3d du, Vector3d dv, out Vector3d normal)
            {
                normal = default;
                return du.TryNormalizeDirection(out var u) && dv.TryNormalizeDirection(out var v) &&
                    u.Cross(v).TryNormalizeDirection(out normal);
            }
        }

        private (Sample Arriving, Sample Leaving)? FindDropKnotCrossing(Sample start, Sample end, bool requireLocal)
        {
            (Sample Arriving, Sample Leaving)? first = null;
            foreach (var line in _dropKnotLines)
            {
                var left = line.Offset(start.Uv);
                var right = line.Offset(end.Uv);
                if (!(left < 0 && right > 0 || left > 0 && right < 0) ||
                    !TryLocateDropKnot(line, start, end, left, right, requireLocal, out var crossing) ||
                    first is { } earlier && earlier.Arriving.Parameter <= crossing.Parameter)
                    continue;

                var exact = line.Snap(crossing.Uv);
                if (!TurnsAtDropKnot(line, exact))
                    continue;
                var source = curve.EvaluateJet(crossing.Parameter, SplineKnotSide.Right);
                var arriving = ReadProjection(crossing.Parameter, source, exact, start.Uv);
                var leaving = ReadProjection(crossing.Parameter, source, exact, end.Uv);
                if (arriving.Accepted && leaving.Accepted)
                    first = (arriving, leaving);
            }
            return first;
        }

        // surface_drop_lib/p3.rs::crossing_leaves_a_sliver. Test #15 compares
        // the trim's poles in UV, independent of the 3D fit tolerance.
        private static bool CrossingLeavesSliver(Point2d start, Point2d end, Point2d crossing)
        {
            const double poleTolerance = SplineTrim.DefaultZoneTolerance / 10;
            return crossing.DistanceTo(start) <= poleTolerance || crossing.DistanceTo(end) <= poleTolerance;
        }

        private bool TryLocateDropKnot(DropKnotLine line, Sample lower, Sample upper, double left, double right,
            bool requireLocal, out Sample crossing)
        {
            crossing = default;
            for (var i = 0; i < 56; i++)
            {
                // Alternate interpolation with bisection so an asymmetric slope cannot stall the bracket.
                var fraction = i % 2 == 0 ? left / (left - right) : .5;
                var t = double.Lerp(lower.Parameter, upper.Parameter, fraction);
                if (!(lower.Parameter < t && t < upper.Parameter))
                    t = double.Lerp(lower.Parameter, upper.Parameter, .5);
                if (!(lower.Parameter < t && t < upper.Parameter))
                    return false;
                var sample = Project(t, SplineKnotSide.Right, lower.Uv, requireLocal);
                if (!sample.Accepted)
                    return false;
                var offset = line.Offset(sample.Uv);
                if (Math.Abs(offset) <= line.Roundoff)
                {
                    crossing = sample;
                    return true;
                }
                if ((left < 0) == (offset < 0))
                {
                    lower = sample;
                    left = offset;
                }
                else
                {
                    upper = sample;
                    right = offset;
                }
            }
            return false;
        }
    }
}
