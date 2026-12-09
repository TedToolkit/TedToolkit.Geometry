// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the pole-sector adjacency in solidcore-tess/src/mesher/mod.rs::cap_fan and closed_boundary.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private ChartTriangle[]? TryFillSizedConeBoundary(BrepFace face, PeriodicFaceChart periodic,
            List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans)
        {
            if (rings is not [var ring] || spans is not [var uses] || (periodic.UPeriod > 0) == (periodic.VPeriod > 0) ||
                !ReferenceEquals(face.Surface, face.NurbsForm) || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null || _readAuthoredGuideTrimParameters ||
                ring.Length != points.Count || ring.Distinct().Count() != ring.Length)
                return null;

            var poleSide = Array.FindIndex(uses, span => span is null);
            if (poleSide < 0 || Array.FindLastIndex(uses, span => span is null) != poleSide)
                return null;
            var nextPole = (poleSide + 1) % ring.Length;
            var firstPole = ring[poleSide];
            var lastPole = ring[nextPole];
            var surface = face.Surface;
            var domain = surface.ActiveSurfaceBounds;
            var alongU = periodic.UPeriod > 0;
            var across = alongU ? domain.V : domain.U;
            var along = alongU ? domain.U : domain.V;
            var atPole = Across(points[firstPole]);
            var apexAtStart = atPole == across.Min;
            if ((!apexAtStart && atPole != across.Max) || !IsWholePeriodPair(points[firstPole], points[lastPole], domain, periodic) ||
                Root(firstPole) != Root(lastPole))
                return null;
            var atRim = apexAtStart ? across.Max : across.Min;
            var apex = Held(firstPole);

            var links = new Dictionary<Side, ChartSpan?>();
            var rim = new List<int>();
            var low = new List<int>();
            var high = new List<int>();
            for (var i = 0; i < ring.Length; i++)
            {
                var index = ring[i];
                var point = points[index];
                if (!domain.Contains(point) || !links.TryAdd(Side.Of(index, ring[(i + 1) % ring.Length]), uses[i]))
                    return null;
                if (Across(point) == atRim)
                    rim.Add(index);
                if (Along(point) == along.Min)
                    low.Add(index);
                else if (Along(point) == along.Max)
                    high.Add(index);
                else if (Across(point) != atRim)
                    return null;
            }
            rim.Sort((a, b) => Along(points[a]).CompareTo(Along(points[b])));
            low.Sort(CompareFromRim);
            high.Sort(CompareFromRim);
            if (rim.Count < 5 || low.Count < 2 || low.Count != high.Count || low[0] != rim[0] || high[0] != rim[^1] ||
                Across(points[low[^1]]) != atPole || Across(points[high[^1]]) != atPole ||
                Root(rim[0]) != Root(rim[^1]) || Root(rim[0]) == Root(firstPole) ||
                !links.TryGetValue(Side.Of(low[^1], high[^1]), out var collapsed) || collapsed.HasValue)
                return null;

            var tolerance = options!.ChordTolerance;
            var reach = Math.Min(tolerance / 4, 1e-9 * (1 + Held(rim[0]).OffsetFrom(apex).Length));
            if (!(reach > 0 && double.IsFinite(reach)))
                return null;

            int? seam = null;
            for (var i = 0; i < low.Count; i++)
            {
                if (Root(low[i]) != Root(high[i]) || Across(points[low[i]]) != Across(points[high[i]]) ||
                    !FitsHeldSample(low[i]) || !FitsHeldSample(high[i]))
                    return null;
                if (i == 0)
                    continue;
                if (CompareFromRim(low[i - 1], low[i]) >= 0 ||
                    !links.TryGetValue(Side.Of(low[i - 1], low[i]), out var left) || left is not { } a ||
                    !links.TryGetValue(Side.Of(high[i - 1], high[i]), out var right) || right is not { } b ||
                    a.Edge != b.Edge || a.IsReversed == b.IsReversed || seam is { } edge && a.Edge.Edge != edge ||
                    !IsSizedConeAxisTrim(a.Trim.ParameterCurve, !alongU, along.Min) ||
                    !IsSizedConeAxisTrim(b.Trim.ParameterCurve, !alongU, along.Max))
                    return null;
                seam = a.Edge.Edge;
            }

            try
            {
                var curve = ReadSizedConeCircularRim(surface, alongU, apexAtStart, atPole, atRim, apex, reach, out var circle);
                // A seam sample can differ from the surface generator by reach. Its point on the
                // held rim-to-apex generator can differ by another reach from the held rim endpoint.
                var seamAllowance = ((RoundedInterval)reach).TightMultiply(2);
                var available = ((RoundedInterval)tolerance).TightSubtract(seamAllowance).Low;
                if (curve is null || !(available > 0))
                    return null;
                for (var i = 1; i < rim.Count; i++)
                {
                    var from = rim[i - 1];
                    var to = rim[i];
                    var interval = new ParameterInterval(Along(points[from]), Along(points[to]));
                    if (!(interval.Length > 0) || Root(from) == Root(to) ||
                        !links.TryGetValue(Side.Of(from, to), out var span) || span is not { } rimSpan ||
                        rimSpan.Edge.Edge == seam || !IsSizedConeAxisTrim(rimSpan.Trim.ParameterCurve, alongU, atRim) ||
                        !IsPositiveRimSector(circle, Held(from), Held(to)) ||
                        !curve.TryBoundCorrespondenceGap(interval, new LineSegment3d(Held(from), Held(to)), new(0, 1), out var gap) ||
                        !(gap <= available))
                        return null;
                }
            }
            catch (Exception error) when (IsGeometryRefusal(error))
            {
                return null;
            }

            // Each rim chord and the apex define a sector. The seam samples subdivide only the two adjacent sectors.
            // The final chart triangle spans the two copies of the same point and is removed during welding.
            var triangles = new ChartTriangle[ring.Length - 2];
            var count = 0;
            var reverse = alongU == apexAtStart;
            for (var i = 0; i + 1 < low.Count; i++)
            {
                Add(low[i], rim[1], low[i + 1]);
                Add(rim[^2], high[i], high[i + 1]);
            }
            for (var i = 1; i + 2 < rim.Count; i++)
                Add(rim[i], rim[i + 1], low[^1]);
            Add(rim[^2], high[^1], low[^1]);

            var welded = ring.Where((_, i) => i != nextPole).ToArray();
            return count == triangles.Length && FindPeriodicBoundarySideCollisions(rings, spans, vertices, triangles) is null &&
                FollowsReducedBoundary(rings, spans, vertices, triangles) && HasWeldedPeriodicIncidence(welded, vertices, triangles)
                ? triangles : null;

            double Along(Point2d point) => alongU ? point.X : point.Y;
            double Across(Point2d point) => alongU ? point.Y : point.X;
            int CompareFromRim(int a, int b) => apexAtStart ? Across(points[b]).CompareTo(Across(points[a])) :
                Across(points[a]).CompareTo(Across(points[b]));
            int Root(int index) => CoincidentRoot(vertices[index]);
            Point3d Held(int index)
            {
                var point = _vertices[Root(index)];
                return new(point.X, point.Y, point.Z);
            }

            bool FitsHeldSample(int index)
            {
                if (!surface.TryGetPointBounds(points[index], out var bounds))
                    return false;
                var lift = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X), new(bounds.Min.Y, bounds.Max.Y),
                    new(bounds.Min.Z, bounds.Max.Z));
                return (lift - new RoundedVector3d(Held(index))).ScaledLength().High <= reach;
            }

            void Add(int a, int b, int c) => triangles[count++] = reverse ? new(a, c, b) : new(a, b, c);
        }

        private static BSplineCurve? ReadSizedConeCircularRim(BSplineSurface surface, bool alongU, bool apexAtStart,
            double atPole, double atRim, Point3d apex, double reach, out Circle3d circle)
        {
            circle = default;
            var acrossKnots = alongU ? surface.KnotsV : surface.KnotsU;
            var alongKnots = alongU ? surface.KnotsU : surface.KnotsV;
            if ((alongU ? surface.DegreeV : surface.DegreeU) != 1 || (alongU ? surface.DegreeU : surface.DegreeV) != 2 ||
                acrossKnots.Length != 4 || acrossKnots[0] != acrossKnots[1] || acrossKnots[2] != acrossKnots[3] ||
                alongKnots is not [var start, var a, var b, var q1, var c, var q2, var d, var q3, var e, var end, var f, var g] ||
                start != a || start != b || q1 != c || q2 != d || q3 != e || end != f || end != g ||
                !(start < q1 && q1 < q2 && q2 < q3 && q3 < end) || surface.Weights.IsEmpty ||
                !HasClampedApexRow(surface, alongU, apexAtStart, atPole, apex))
                return null;

            // Equal weights on the two rows make each generator exactly affine in the transverse parameter.
            var weights = surface.Weights;
            var stride = alongU ? 2 : 1;
            var row = alongU ? 1 : 9;
            for (var i = 0; i < 9; i++)
                if (weights[i * stride] != weights[i * stride + row])
                    return null;

            var rim = alongU ? surface.CreateIsoCurveAtV(atRim) : surface.CreateIsoCurveAtU(atRim);
            if (!rim.TryReadOffsetCircle(reach, out circle, out var sweep) || sweep != Math.Tau ||
                !MatchesSizedConeQuarterControls(rim, circle, reach))
                return null;
            var height = circle.Frame.ToLocal(apex);
            if (!(Math.Abs(height.Z) > reach && double.Hypot(height.X, height.Y) <= reach))
                return null;
            Span<double> quarters = [start, q1, q2, q3, end];
            for (var i = 1; i < quarters.Length; i++)
            {
                var span = new ParameterInterval(quarters[i - 1], quarters[i]);
                if (!rim.TryGetCircularHausdorffBound(rim, span, span, circle, out var deviation) || !(deviation <= reach))
                    return null;
            }
            return rim;
        }

        private static bool MatchesSizedConeQuarterControls(BSplineCurve rim, Circle3d circle, double reach)
        {
            ReadOnlySpan<Point2d> directions =
                [new(1, 0), new(1, 1), new(0, 1), new(-1, 1), new(-1, 0), new(-1, -1), new(0, -1), new(1, -1), new(1, 0)];
            var weights = rim.Weights;
            if (weights.Length != directions.Length)
                return false;
            var weightRoundoff = 64 * (double.BitIncrement(1) - 1);
            var oddWeight = Math.Sqrt(.5);
            for (var i = 0; i < directions.Length; i++)
            {
                var p = circle.Frame.ToLocal(rim.ControlPoints[i]);
                var expected = directions[i];
                var expectedWeight = (i & 1) == 0 ? 1 : oddWeight;
                if (!(Math.Abs(weights[i] / weights[0] - expectedWeight) <= weightRoundoff) ||
                    !(double.Hypot(double.Hypot(p.X - expected.X * circle.Radius, p.Y - expected.Y * circle.Radius), p.Z) <= reach))
                    return false;
            }
            return true;
        }

        private static bool IsPositiveRimSector(Circle3d circle, Point3d first, Point3d last)
        {
            var a = circle.Frame.ToLocal(first);
            var b = circle.Frame.ToLocal(last);
            var ax = (RoundedInterval)a.X;
            var ay = (RoundedInterval)a.Y;
            return ax.TightMultiply(b.Y).TightSubtract(ay.TightMultiply(b.X)).Low > 0 &&
                ax.TightMultiply(b.X).TightAdd(ay.TightMultiply(b.Y)).Low > 0;
        }

        private static bool IsSizedConeAxisTrim(ICurve3d curve, bool alongU, double fixedCoordinate) => curve switch
        {
            LineSegment3d line => AtSide(line.Start, alongU, fixedCoordinate) && AtSide(line.End, alongU, fixedCoordinate),
            BSplineCurve { Degree: 1, ControlPoints: [var first, var last] } =>
                AtSide(first, alongU, fixedCoordinate) && AtSide(last, alongU, fixedCoordinate),
            BSplineCurve2d { Degree: 1, ControlPoints: [var first, var last] } =>
                (alongU ? first.Y : first.X) == fixedCoordinate && (alongU ? last.Y : last.X) == fixedCoordinate,
            HomogeneousBSplineCurve2d { Degree: 1, ControlPoints: [var first, var last] } =>
                first.Weight > 0 && last.Weight > 0 &&
                (alongU ? first.Numerator.Y : first.Numerator.X) == fixedCoordinate * first.Weight &&
                (alongU ? last.Numerator.Y : last.Numerator.X) == fixedCoordinate * last.Weight,
            _ => false,
        };

        private static bool AtSide(Point3d point, bool alongU, double fixedCoordinate) =>
            (alongU ? point.Y : point.X) == fixedCoordinate && point.Z == 0;
    }
}
