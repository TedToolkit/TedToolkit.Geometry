// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// A scalar specialization of the rolling-ball station and patch bounds in
// solidcore-kernel/src/blend/fillet_section/{certificate,recertify}.rs for #25628.

using I = TedToolkit.Geometry.RoundedInterval;
using J = TedToolkit.Geometry.IntervalTaylor;
using Jet = TedToolkit.Geometry.IntervalTaylorVector;
using Box = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // A constant round between a vertical cubic extrusion and a horizontal plane
    // has only one unknown. The first support's U fixes both contacts and the
    // plane fixes their heights. Keep the original control nets and knot clocks.
    private bool? CertifyExtrudedRound(CircularRoundSurface3d round, double tolerance)
    {
        if (this is not { DegreeU: 3, DegreeV: 2, ControlPointCountV: 3, ControlPointCountU: >= 256 and <= 4096 } ||
            Weights.IsEmpty || round.Leader is not BSplineCurve { Degree: 3, Weights.IsEmpty: true } leader ||
            round.FirstSeed is not BSplineCurve2d { Degree: 3 } seed ||
            round.SecondSeed is not BSplineCurve2d { Degree: 3 } planeSeed ||
            !seed.Knots.SequenceEqual(KnotsU) || !planeSeed.Knots.SequenceEqual(KnotsU) ||
            ExactRoundBuilder.ReadRoundSupportSpline(round.First.Surface) is not
                { DegreeU: 3, DegreeV: 1, ControlPointCountV: 2, ControlPointCountU: >= 4 and <= 64 } wall ||
            round.Second.Surface is not BSplineSurface { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } plane ||
            !(round.First.SignedOffset < 0 && round.First.SignedOffset == round.Second.SignedOffset) ||
            wall.Weights.ContainsAnyExcept(1d) || plane.Weights.ContainsAnyExcept(1d) ||
            !CubicPieces(wall.KnotsU) || !CubicPieces(KnotsU) || !CubicPieces(leader.Knots) ||
            !LinearBezier(wall.KnotsV) || !LinearBezier(plane.KnotsU) || !LinearBezier(plane.KnotsV))
            return null;

        if (KnotsV[0] != KnotsV[2] || KnotsV[^1] != KnotsV[^3])
            return RejectAt((KnotsU[3] + KnotsU[4]) / 2);

        var radius = -round.First.SignedOffset;
        var top = plane.ControlPoints[0];
        var opposite = plane.ControlPoints[3];
        var station = top.Z - radius;
        var domain = wall.ActiveSurfaceBounds;
        // The STEP plane can have a few ulps of tilt. Bound both its height
        // variation and the radius times its normal's transverse component.
        if (plane.ControlPoints[1] != (top with { X = opposite.X }) ||
            plane.ControlPoints[2] != (opposite with { X = top.X }) ||
            !(top.X > opposite.X && top.Y < opposite.Y && domain.V.Contains(station) &&
              top.Z > domain.V.Min && top.Z < domain.V.Max && radius > 128 * tolerance))
            return null;
        var tilt = ((I)opposite.Z - top.Z) / ((I)opposite.Y - top.Y);
        if (tilt.Magnitude > 1e-12)
            return null;
        var segments = new List<ExtrudedRoundSegment>();
        for (var i = 0; i < wall.ControlPointCountU; i++)
        {
            var a = wall.ControlPoints[2 * i];
            var b = wall.ControlPoints[2 * i + 1];
            if (a.X != b.X || a.Y != b.Y || a.Z != domain.V.Min || b.Z != domain.V.Max)
                return null;
            if (i % 3 == 0 && i + 3 < wall.ControlPointCountU)
                segments.Add(new(wall, i, station));
        }

        var first = new Point3d[ControlPointCountU];
        var second = new Point3d[ControlPointCountU];
        var scale = Weights[0];
        var diagonal = Box.SquareRoot(.5) * scale;
        var relative = 0d;
        var displaced = 0d;
        var worst = 0;
        for (var i = 0; i < first.Length; i++)
        {
            var a = ControlPoints[3 * i];
            var b = ControlPoints[3 * i + 2];
            var mid = ControlPoints[3 * i + 1];
            first[i] = a with { Z = station };
            second[i] = b with { Z = station };
            var guess = seed.ControlPoints[i];
            var partner = planeSeed.ControlPoints[i];
            if (!(guess.X >= domain.U.Min - 1e-12 && guess.X <= domain.U.Max + 1e-12) ||
                Math.Abs(guess.Y - station) > round.Tolerance || !plane.ActiveSurfaceBounds.Contains(partner) ||
                plane.Evaluate(partner.X, partner.Y).OffsetFrom(b).Length > round.Tolerance)
                return null;
            var prior = displaced;
            displaced = Math.Max(displaced, ((I)a.Z - station).Magnitude);
            displaced = Math.Max(displaced, ((I)b.Z - top.Z).Magnitude);
            displaced = Math.Max(displaced, Box.SquareRoot((Box.From(mid) - Box.From(a with { Z = top.Z })).SquaredLength).High);
            if (displaced > prior)
                worst = i;
            for (var k = 0; k < 3; k++)
                relative = Math.Max(relative, ((I)Weights[3 * i + k] / (k == 1 ? diagonal : (I)scale) - 1).Magnitude);
        }
        // The rational quadratic control triangle has relative weights 1, cos(pi/4), 1.
        // Perturbing positive weights by e shifts a convex combination at most
        // diameter*e/(1-e). Charge the contact solve and the near-horizontal plane too.
        var diameter = 4 * GetControlNetBounds().MaximumMagnitude;
        var heightError = ((I)top.Z - opposite.Z).Magnitude + (I)radius * tilt.Magnitude +
            ((I)top.Z - radius - station).Magnitude;
        var residual = (4 * (I)round.Tolerance + 2 * heightError).High;
        var error = (I)displaced + (I)diameter * relative / ((I)1 - relative) +
            64 * (I)round.Tolerance + 16 * heightError;
        var available = ((I)tolerance - error).Low;
        if (!(relative < .01 && available > 0))
            return RejectAt((KnotsU[worst + 1] + KnotsU[worst + 2] + KnotsU[worst + 3]) / 3);

        var range = ActiveSurfaceBounds.U;
        var aSpans = CurveTaylorSpan.Read(new BSplineCurve(3, first, KnotsU), range, default, 0);
        var bSpans = CurveTaylorSpan.Read(new BSplineCurve(3, second, KnotsU), range, default, 0);
        var seeds = CurveTaylorSpan.ReadSeeds(seed, range);
        var guides = CurveTaylorSpan.Read(leader, range, default, 0);
        if (guides.Length == 0 || seeds.Length == 0 || aSpans.Length != seeds.Length || bSpans.Length != seeds.Length ||
            !SplineSupportRoundChart.HasContinuousTangent(leader, guides, range))
            return null;
        var guide = 0;
        var remaining = 32768;
        for (var i = 0; i < seeds.Length; i++)
        {
            var cell = seeds[i].Domain;
            while (guide + 1 < guides.Length && guides[guide].Domain.Max <= cell.Min)
                guide++;
            if (!cell.IsContainedBy(guides[guide].Domain))
                return null;
            var check = new ExtrudedRoundStation(aSpans[i], bSpans[i], guides[guide], seeds[i], segments,
                radius, available, residual);
            if (!check.Certify(cell, 0, ref remaining))
                return RejectAt(cell.Midpoint);
        }
        return true;

        // A failing witness can reject a damaged net. An inconclusive bound
        // always leaves the general chart certifier in charge.
        bool? RejectAt(double u)
        {
            u = ActiveSurfaceBounds.U.Clamp(u);
            try
            {
                foreach (var v in new[] { 0d, .5, 1d })
                    if (Evaluate(u, v).OffsetFrom(round.Evaluate(u, v)).Length > 2 * tolerance + 64 * round.Tolerance)
                        return false;
            }
            catch (ArithmeticException)
            {
                return null;
            }
            return null;
        }

        static bool LinearBezier(ReadOnlySpan<double> knots) => knots[0] == knots[1] && knots[2] == knots[3];

        static bool CubicPieces(ReadOnlySpan<double> knots)
        {
            if (knots.Length % 3 != 2 || knots[0] != knots[3] || knots[^1] != knots[^4])
                return false;
            for (var i = 4; i < knots.Length - 4; i += 3)
                if (!(knots[i - 1] < knots[i] && knots[i] == knots[i + 2]))
                    return false;
            return true;
        }
    }


    // One cubic Bezier span of the extruded wall, evaluated as a polynomial.
    // Use the span's own continuation when a seed enclosure straddles a knot.
    private readonly struct ExtrudedRoundSegment
    {
        internal ParameterInterval Domain { get; }
        private readonly Box _a, _b, _c, _d;

        internal ExtrudedRoundSegment(BSplineSurface wall, int index, double height)
        {
            Domain = new(wall.KnotsU[index + 3], wall.KnotsU[index + 4]);
            var a = Box.From(wall.ControlPoints[2 * index] with { Z = height });
            var b = Box.From(wall.ControlPoints[2 * index + 2] with { Z = height });
            var c = Box.From(wall.ControlPoints[2 * index + 4] with { Z = height });
            var d = Box.From(wall.ControlPoints[2 * index + 6] with { Z = height });
            _a = a;
            _b = (b - a) * 3;
            _c = (c - b * 2 + a) * 3;
            _d = d - c * 3 + b * 3 - a;
        }

        internal (Jet Foot, Jet Center) Read(J parameter, double radius)
        {
            var t = (parameter - (I)Domain.Min) / ((I)Domain.Max - Domain.Min);
            Jet a = _a, b = _b, c = _c, d = _d;
            var foot = a + (b + (c + d * t) * t) * t;
            var tangent = b + (c * (I)2 + d * (I)3 * t) * t;
            var normal = new Jet(tangent.Y, default(J) - tangent.X, default) / tangent.SquaredLength().Sqrt();
            return (foot, foot - normal * (I)radius);
        }
    }

    private sealed class ExtrudedRoundStation(CurveTaylorSpan first, CurveTaylorSpan second, CurveTaylorSpan guide,
        CurveTaylorSpan seed, List<ExtrudedRoundSegment> segments, double radius, double budget, double tolerance)
    {
        internal bool Certify(ParameterInterval cell, int depth, ref int remaining)
        {
            if (--remaining < 0)
                return false;
            var middle = cell.Midpoint;
            if (Enclose(cell, middle))
                return true;
            return depth < 14 && cell.Min < middle && middle < cell.Max &&
                Certify(new(cell.Min, middle), depth + 1, ref remaining) &&
                Certify(new(middle, cell.Max), depth + 1, ref remaining);
        }

        private bool Enclose(ParameterInterval cell, double middle)
        {
            if (!first.TryRead(middle, middle, out var a) || !first.TryRead(cell.Min, cell.Max, out var allA) ||
                !second.TryRead(middle, middle, out var b) || !second.TryRead(cell.Min, cell.Max, out var allB) ||
                !guide.TryRead(middle, middle, out var l) || !guide.TryRead(cell.Min, cell.Max, out var allL) ||
                !seed.TryRead(middle, middle, out var t) || !seed.TryRead(cell.Min, cell.Max, out var allT))
                return false;

            const double reach = 1e-6;
            var x = new I(cell.Min, cell.Max) - middle;
            var search = allT.X[0] + new I(-reach, reach);
            var found = false;
            foreach (var segment in segments)
            {
                if (search.High < segment.Domain.Min || search.Low > segment.Domain.Max)
                    continue;
                found = true;
                var (p, c) = segment.Read(t.X, radius);
                var (allP, allC) = segment.Read(allT.X, radius);
                var h = Bound((c - l).Dot(l.Derivative()), (allC - allL).Dot(allL.Derivative()), x);
                // Solve (C - L).L' = 0 in the first support parameter. A strictly
                // positive derivative and a correction interior to the search box
                // isolate the local root. Retain its sign in the two rail bounds.
                J u = search;
                u[1] = 1;
                var (foot, center) = segment.Read(u, radius);
                var direction = allL.Read(1);
                var slope = center.Read(1).Dot(direction);
                if (!(slope.Low > 0))
                    return false;
                var residual = new I(-tolerance, tolerance) * Box.SquareRoot(direction.SquaredLength);
                var shift = (residual - h) / slope;
                if (!(shift.Magnitude < reach))
                    return false;
                var firstError = Difference(p - a, allP - allA, x) + foot.Read(1) * shift;
                var secondError = Difference(c - b, allC - allB, x) + center.Read(1) * shift;
                var limit = ((I)budget).Square().Low;
                if (!(firstError.SquaredLength.High <= limit && secondError.SquaredLength.High <= limit))
                    return false;
            }
            return found;
        }

        private static Box Difference(Jet center, Jet whole, I x) =>
            new(Bound(center.X, whole.X, x), Bound(center.Y, whole.Y, x), Bound(center.Z, whole.Z, x));

        // Taylor coefficients through order five at the midpoint, with a
        // sixth-order interval remainder over the entire current cell.
        private static I Bound(J center, J whole, I x)
        {
            var square = x.Square();
            return center[0] + square * (center[2] + square * (center[4] + square * whole[6])) +
                x * (center[1] + square * (center[3] + square * center[5]));
        }
    }
}
