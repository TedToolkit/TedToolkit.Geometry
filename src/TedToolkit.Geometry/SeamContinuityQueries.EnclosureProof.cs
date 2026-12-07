// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the foot reach and normal enclosures in query/seam_bound.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using SurfaceJet = TedToolkit.Geometry.SurfaceCertification.GapSurfaceJet;

namespace TedToolkit.Geometry;

public static partial class SeamContinuityQueries
{
    private sealed partial class SeamAngleProof
    {
        private const double AsinRoundoff = 1e-14;
        private const int FootGrowths = 4;
        private const int MaximumNormalParts = 16;

        private static Side? PrepareSide(BSplineCurve curve, BSplineSurface surface, double[] parameters,
            CancellationToken cancellationToken)
        {
            if (surface.GetKnotContinuities(SurfaceParameterAxis.U).MinimumInterior == SurfaceContinuityLevel.Discontinuous ||
                surface.GetKnotContinuities(SurfaceParameterAxis.V).MinimumInterior == SurfaceContinuityLevel.Discontinuous)
                return null;
            if (ReadFlatNormal(surface.ControlPoints) is { } normal)
                return new(surface, [], normal, []);

            var points = new Point2d[parameters.Length];
            var collapsed = ReadCollapsedSides(surface);
            var middle = points.Length / 2;
            // An endpoint on a collapsed side has no unique parameter. Follow
            // the regular part of the seam toward both ends to seed those feet.
            for (var i = middle; i < points.Length; i++)
                if (!TryProject(i, i == middle ? null : points[i - 1]))
                    return null;
            for (var i = middle - 1; i >= 0; i--)
                if (!TryProject(i, points[i + 1]))
                    return null;
            return new(surface, points, null, collapsed);

            bool TryProject(int i, Point2d? hint)
            {
                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    var site = curve.Evaluate(parameters[i]);
                    if (ReadApexParameters(surface.ActiveSurfaceBounds, collapsed, site, hint) is { } apex)
                        points[i] = apex;
                    else if (surface.TryDropPoint(site, out var drop, preferredParameters: hint))
                        points[i] = drop.Parameters;
                    else
                        return false;
                    return true;
                }
                catch (ArithmeticException)
                {
                    return false;
                }
            }
        }

        private double? ReadUpper(SeamPiece piece, double limit)
        {
            if (!ReadSide(_first, piece, out var a) || !ReadSide(_second, piece, out var b))
                return null;
            double? followed = null;
            if (a.Motion is { } firstMotion && b.Motion is { } secondMotion)
            {
                var dot = firstMotion.Center.Dot(secondMotion.Center);
                var sign = dot.Low + dot.High < 0 ? -1d : 1d;
                var normal = firstMotion.Center - secondMotion.Center * sign;
                var derivative = firstMotion.Derivative - secondMotion.Derivative * sign;
                var width = Math.BitIncrement(Math.Max(piece.Midpoint - piece.Min, piece.Max - piece.Midpoint));
                var chord = (normal + derivative * new Interval(-width, width)).ScaledLength().High;
                var angle = (Interval)UpperAngle(chord) + firstMotion.FootAngle + secondMotion.FootAngle;
                if (angle.IsFinite)
                    followed = Math.Min(Math.PI / 2, angle.High);
                // The cross product of the two raw normals eliminates their shared
                // part too. This avoids subtracting two separately widened unit derivatives.
                var raw = firstMotion.RawCenter - secondMotion.RawCenter * sign;
                var rawDerivative = firstMotion.RawDerivative - secondMotion.RawDerivative * sign;
                var difference = (raw + rawDerivative * new Interval(-width, width)).ScaledLength().High;
                var length = Math.Max(firstMotion.MinimumRawLength, secondMotion.MinimumRawLength);
                var sine = ((Interval)difference / length).High;
                var rawAngle = Math.BitIncrement(Math.Asin(Math.Clamp(sine, 0, 1)) * (1 + AsinRoundoff));
                var rawUpper = ((Interval)rawAngle + firstMotion.FootAngle + secondMotion.FootAngle).High;
                if (double.IsFinite(rawUpper))
                    followed = Math.Min(followed ?? Math.PI / 2, rawUpper);
                if (followed is { } upper && upper <= limit)
                    return upper;
            }

            var coneUpper = 0d;
            foreach (var n in a.Cones)
            foreach (var m in b.Cones)
            {
                var chord = Math.Min((n.Normal - m.Normal).ScaledLength().High, (n.Normal + m.Normal).ScaledLength().High);
                var angle = ((Interval)UpperAngle(chord) + n.Radius + m.Radius).High;
                coneUpper = Math.Max(coneUpper, Math.Min(Math.PI / 2, angle));
            }
            return followed is { } bound ? Math.Min(coneUpper, bound) : coneUpper;
        }

        private bool ReadSide(Side side, SeamPiece piece, out NormalBand band)
        {
            band = default;
            if (side.FlatNormal is { } normal)
            {
                band = new([new(normal, 0)], new(normal, default, 0, normal, default, normal.ScaledLength().Low));
                return true;
            }
            var i = piece.Segment;
            var projection = new Projection(_stations[i], _stations[i + 1], side.Points[i], side.Points[i + 1]);
            var bounds = side.Surface.ActiveSurfaceBounds;
            var (u, v) = projection.Read(new(piece.Min, piece.Max), bounds);
            if (!TryReadGap(side.Surface, bounds, projection, piece, u, v, out var gap))
                return false;
            if (!TryReadFootReach(side.Surface, bounds, u, v, gap, out var reach))
                return TryReadApexBand(side, piece, u, v, gap, out band);
            var footU = Grow(u, reach, bounds.U);
            var footV = Grow(v, reach, bounds.V);
            var normalU = footU;
            var normalV = footV;
            var creaseU = IncludeOtherNormalSide(ref normalU, side.Surface.KnotsU, side.Surface.DegreeU, bounds.U);
            var creaseV = IncludeOtherNormalSide(ref normalV, side.Surface.KnotsV, side.Surface.DegreeV, bounds.V);
            if (!creaseU && !creaseV && reach > Math.Max(bounds.Width, bounds.Height) * 1e-10 &&
                SurfaceCertification.TryReadGapCurveJetAcrossSpans(_curve, new(piece.Min, piece.Max), 0, out var seam))
                NarrowNearest(side.Surface, bounds, seam.Position, ref normalU, ref normalV);
            if (!TryReadCones(side.Surface, normalU, normalV, out var cones))
                return TryReadApexBand(side, piece, u, v, gap, out band);
            var motion = creaseU || creaseV ? null : ReadMotion(side.Surface, bounds, projection, piece, u, v, footU, footV, reach);
            band = new(cones, motion);
            return true;
        }

        private bool TryReadGap(BSplineSurface surface, Bounds2d bounds, Projection trace, SeamPiece piece,
            Interval u, Interval v, out double gap)
        {
            gap = double.PositiveInfinity;
            if (!ReadPointGap(piece.Min, SplineKnotSide.Right, out var a) ||
                !ReadPointGap(piece.Max, SplineKnotSide.Left, out var b))
                return false;
            var end = Math.Max(a, b);
            if (piece.Min == piece.Max)
            {
                gap = end;
                return true;
            }
            var parameters = new Interval(piece.Min, piece.Max);
            var (du, dv) = trace.Rates;
            var width = ((Interval)piece.Max).TightSubtract(piece.Min);
            if (SurfaceCertification.TryReadGapCurveJetAcrossSpans(_curve, parameters, 2, out var seam) &&
                TryReadSeamJet(surface, u, v, 2, out var lift))
            {
                var second = lift.UU * du.Square() + lift.UV * (2 * du * dv) + lift.VV * dv.Square();
                gap = (((Interval)end) + width.Square() * (seam.Second - second).ScaledLength() / 8).High;
            }
            if (!double.IsFinite(gap) &&
                SurfaceCertification.TryReadGapCurveJetAcrossSpans(_curve, parameters, 1, out seam) &&
                TryReadSeamJet(surface, u, v, 1, out lift))
            {
                var first = lift.U * du + lift.V * dv;
                gap = (((Interval)end) + width * (seam.First - first).ScaledLength()).High;
            }
            return double.IsFinite(gap);

            bool ReadPointGap(double parameter, SplineKnotSide side, out double distance)
            {
                distance = default;
                var (x, y) = trace.Read(parameter, bounds);
                if (!SurfaceCertification.TryReadGapCurveJet(_curve, parameter, 0, side, out var point) ||
                    !TryReadSeamJet(surface, x, y, 0, out var target))
                    return false;
                distance = (point.Position - target.Position).ScaledLength().High;
                return double.IsFinite(distance);
            }
        }

        private static bool TryReadFootReach(BSplineSurface surface, Bounds2d domain, Interval u, Interval v,
            double gap, out double reach)
        {
            reach = default;
            var sigma = ReadSmallestStretch(surface, u, v);
            if (!(sigma > 0))
                return false;
            if (gap == 0)
                return true;

            // Any closest foot has spatial distance at most twice the lift gap from its
            // trace point. The average Jacobian on the joining segment lies in the same hull.
            var displacement = ((Interval)2 * gap).High;
            var radius = ((Interval)2 * displacement / sigma).High;
            for (var i = 0; i < FootGrowths; i++)
            {
                if (!double.IsFinite(radius))
                    return false;
                sigma = ReadSmallestStretch(surface, Grow(u, radius, domain.U), Grow(v, radius, domain.V));
                if (!(sigma > 0))
                    return false;
                reach = ((Interval)displacement / sigma).High;
                // Strict containment rules out a minimizer on an artificial side of the box.
                if (reach < radius)
                    return true;
                radius = ((Interval)2 * reach).High;
            }
            return false;
        }

        private static double ReadSmallestStretch(BSplineSurface surface, Interval u, Interval v)
        {
            if (!TryReadSeamJet(surface, u, v, 1, out var partials))
                return 0;
            var area = partials.U.Cross(partials.V).ScaledLength().Low;
            var norm = (partials.U.LengthSquared() + partials.V.LengthSquared()).High;
            // The product of the two singular values is the area scale. The
            // Frobenius norm is an upper bound on the larger singular value.
            return area > 0 && double.IsFinite(norm) && norm > 0
                ? ((Interval)area / Math.BitIncrement(Math.Sqrt(norm))).Low : 0;
        }

        private static bool TryReadCones(BSplineSurface surface, Interval u, Interval v, out NormalCone[] result)
        {
            result = [];
            var rows = CutNormalBox(u, surface.KnotsU, surface.DegreeU);
            var columns = CutNormalBox(v, surface.KnotsV, surface.DegreeV);
            if ((long)rows.Count * columns.Count > MaximumNormalParts)
                return false;
            var cones = new NormalCone[rows.Count * columns.Count];
            var i = 0;
            foreach (var x in rows)
            foreach (var y in columns)
            {
                if (!TryReadSeamJet(surface, x, y, 1, out var p))
                    return false;
                var directions = p.U.Cross(p.V);
                if (!TryReadDirectionCone(directions, out var cone))
                {
                    if (!TryReadUnit(directions, out var normal, out _))
                        return false;
                    cone = new(normal, 0);
                }
                cones[i++] = cone;
            }
            result = cones;
            return true;
        }

        private static List<Interval> CutNormalBox(Interval range, ReadOnlySpan<double> knots, int degree)
        {
            var pieces = new List<Interval>();
            var from = range.Low;
            for (var i = degree + 1; i < knots.Length - degree - 1;)
            {
                var knot = knots[i];
                if (knot >= range.High)
                    break;
                var next = i + 1;
                while (next < knots.Length && knots[next] == knot)
                    next++;
                if (knot > from && next - i >= degree)
                {
                    pieces.Add(new(from, knot));
                    from = knot;
                }
                i = next;
            }
            pieces.Add(new(from, range.High));
            return pieces;
        }

        private static bool IncludeOtherNormalSide(ref Interval range, ReadOnlySpan<double> knots, int degree,
            ParameterInterval domain)
        {
            var touchesCrease = false;
            for (var i = degree + 1; i < knots.Length - degree - 1;)
            {
                var knot = knots[i];
                if (knot > range.High)
                    break;
                var next = i + 1;
                while (next < knots.Length && knots[next] == knot)
                    next++;
                if (knot >= range.Low && knot > domain.Min && knot < domain.Max && next - i >= degree)
                {
                    touchesCrease = true;
                    // Include both normal limits when a foot box ends on a crease.
                    if (knot == range.Low)
                        range = new(Math.BitDecrement(knot), range.High);
                    if (knot == range.High)
                        range = new(range.Low, Math.BitIncrement(knot));
                }
                i = next;
            }
            return touchesCrease;
        }

        private static NormalMotion? ReadMotion(BSplineSurface surface, Bounds2d domain, Projection trace, SeamPiece piece,
            Interval u, Interval v, Interval footU, Interval footV, double reach)
        {
            var (midU, midV) = trace.Read(piece.Midpoint, domain);
            if (!TryReadSeamJet(surface, midU, midV, 1, out var middle))
                return null;
            var rawCenter = middle.U.Cross(middle.V);
            if (!TryReadUnit(rawCenter, out var center, out _) ||
                !TryReadSeamJet(surface, u, v, 2, out var p) ||
                !TryReadUnit(p.U.Cross(p.V), out var unit, out var length))
                return null;

            var (du, dv) = trace.Rates;
            var (nu, nv) = NormalPartials(p);
            var nd = nu * du + nv * dv;
            var derivative = (nd - unit * unit.Dot(nd)) / length;
            var footAngle = 0d;
            if (reach > 0)
            {
                if (!TryReadSeamJet(surface, footU, footV, 2, out var feet))
                    return null;
                var footLength = feet.U.Cross(feet.V).ScaledLength().Low;
                if (!(footLength > 0))
                    return null;
                var (fu, fv) = NormalPartials(feet);
                var squared = fu.LengthSquared() + fv.LengthSquared();
                var slope = Math.BitIncrement(Math.Sqrt(squared.High));
                footAngle = UpperAngle(((Interval)slope * reach / footLength).High);
            }
            return derivative.IsFinite ? new(center, derivative, footAngle, rawCenter, nd, length.Low) : null;
        }

        private static (RoundedVector3d U, RoundedVector3d V) NormalPartials(SurfaceJet p) =>
            (p.UU.Cross(p.V) + p.U.Cross(p.UV), p.UV.Cross(p.V) + p.U.Cross(p.VV));

        private static bool TryReadSeamJet(BSplineSurface surface, Interval u, Interval v, int order, out SurfaceJet jet) =>
            SurfaceCertification.TryReadGapSurfaceJet(surface, u, v, order, out jet, useDifferenceNets: true);

        private static RoundedVector3d? ReadFlatNormal(ReadOnlySpan<Point3d> points)
        {
            var origin = points[0];
            Vector3d a = default, b = default;
            RoundedVector3d normal = default;
            foreach (var point in points[1..])
            {
                if (!TryExactDifference(point, origin, out var vector))
                    return null;
                if (a == default)
                    a = vector;
                else if (TryReadUnit(new RoundedVector3d(a).Cross(new(vector)), out normal, out _))
                {
                    b = vector;
                    break;
                }
            }
            if (b == default)
                return null;
            foreach (var point in points[1..])
            {
                if (!TryExactDifference(point, origin, out var vector) ||
                    !FloatingPointExpansion.TryDeterminant(a, b, vector, out var determinant) ||
                    !FloatingPointExpansion.IsZero(determinant))
                    return null;
            }
            // A planar net has a constant normal line even at a collapsed side of its chart.
            return normal;
        }

        private static bool TryExactDifference(Point3d a, Point3d b, out Vector3d difference)
        {
            difference = a.OffsetFrom(b);
            return difference.IsFinite && Exact(a.X, b.X, difference.X) &&
                Exact(a.Y, b.Y, difference.Y) && Exact(a.Z, b.Z, difference.Z);

            static bool Exact(double x, double y, double value)
            {
                var part = value - x;
                return (x - (value - part)) + (-y - part) == 0;
            }
        }

        private static Interval Grow(Interval value, double margin, ParameterInterval bounds) =>
            new(Math.Max(bounds.Min, margin == 0 ? value.Low : Math.BitDecrement(value.Low - margin)),
                Math.Min(bounds.Max, margin == 0 ? value.High : Math.BitIncrement(value.High + margin)));

        private static bool TryReadUnit(RoundedVector3d raw, out RoundedVector3d normal, out Interval length)
        {
            normal = default;
            length = raw.ScaledLength();
            if (!(length.Low > 0 && length.IsFinite))
                return false;
            normal = raw / length;
            return normal.IsFinite;
        }

        private static double UpperAngle(double chord) =>
            Math.Min(Math.PI / 2, Math.BitIncrement(2 * Math.Asin(Math.Clamp(chord / 2, 0, 1)) * (1 + AsinRoundoff)));

        private static double? LowerAngle(RoundedVector3d a, RoundedVector3d b)
        {
            var dot = a.Dot(b);
            if (!(dot.Low > 0 || dot.High < 0))
                return null;
            var chord = (dot.Low > 0 ? a - b : a + b).ScaledLength().Low;
            return Math.Max(0, Math.BitDecrement(2 * Math.Asin(Math.Clamp(chord / 2, 0, 1)) * (1 - AsinRoundoff)));
        }

        private sealed record Side(BSplineSurface Surface, Point2d[] Points, RoundedVector3d? FlatNormal, CollapsedSide[] ApexSides);
        private readonly record struct NormalMotion(RoundedVector3d Center, RoundedVector3d Derivative, double FootAngle,
            RoundedVector3d RawCenter, RoundedVector3d RawDerivative, double MinimumRawLength);
        private readonly record struct NormalBand(NormalCone[] Cones, NormalMotion? Motion);
        private readonly record struct NormalCone(RoundedVector3d Normal, double Radius);

        private readonly record struct Projection(double Min, double Max, Point2d Start, Point2d End)
        {
            private Interval Width => ((Interval)Max).TightSubtract(Min);
            internal (Interval U, Interval V) Rates =>
                (((Interval)End.X).TightSubtract(Start.X).TightDivide(Width),
                    ((Interval)End.Y).TightSubtract(Start.Y).TightDivide(Width));

            internal (Interval U, Interval V) Read(Interval parameters, Bounds2d domain)
            {
                var t = parameters.TightSubtract(Min).TightDivide(Width);
                var fraction = new Interval(Math.Clamp(t.Low, 0, 1), Math.Clamp(t.High, 0, 1));
                return (Interpolate(Start.X, End.X, domain.U), Interpolate(Start.Y, End.Y, domain.V));

                Interval Interpolate(double a, double b, ParameterInterval bounds)
                {
                    var value = ((Interval)a).TightAdd(((Interval)b).TightSubtract(a).TightMultiply(fraction));
                    var low = Math.Max(value.Low, Math.Min(a, b));
                    var high = Math.Min(value.High, Math.Max(a, b));
                    return new(Math.Max(bounds.Min, low), Math.Min(bounds.Max, high));
                }
            }
        }
    }
}
