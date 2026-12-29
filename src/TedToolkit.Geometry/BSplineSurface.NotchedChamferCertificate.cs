// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Conditions the contact coordinates used in solidcore-kernel/src/blend/fillet_section/
// {certificate,recertify}.rs for the unequal chord in solidcore-ops/tests/measure.rs (#25627).

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // The Newton box in BlendStationProof uses one half-width across four
    // parameters. A large motion along a generator can make that width wider
    // than an angular span on the other support. Change only the units of U
    // on the ill-scaled supports. Keep both source surfaces and their UV trims
    // unchanged on the body.
    private bool? CertifyConditionedChamfer(ChamferSurface3d chord, ProceduralBlendParameterMap map, double tolerance)
    {
        if (chord.PlanarChart != null || chord.PlanarRound != null || map.Offset != default ||
            map.Scale != new Vector2d(1, 1) || !Weights.IsEmpty || ControlPoints.Length > 256 ||
            (map.SwapAxes ? (DegreeV, DegreeU) : (DegreeU, DegreeV)) != (3, 1) ||
            (map.SwapAxes ? ActiveSurfaceBounds.U : ActiveSurfaceBounds.V) != new ParameterInterval(0, 1) ||
            chord.Leader is not BSplineCurve { Degree: 3, Weights.IsEmpty: true, ControlPoints.Length: <= 64 } ||
            chord.FirstSeed is not BSplineCurve2d { Degree: 3, ControlPoints.Length: <= 128 } firstSeed ||
            chord.SecondSeed is not BSplineCurve2d { Degree: 3, ControlPoints.Length: <= 128 } secondSeed)
            return null;

        var firstCylinder = IsCylinder(chord.First);
        var secondCylinder = IsCylinder(chord.Second);
        var straight = firstCylinder && secondCylinder;
        if (!straight && !(firstCylinder && IsRim(chord.Second) || secondCylinder && IsRim(chord.First)))
            return null;

        // A straight pair has effectively stationary angular seeds. A curved
        // rim also advances slightly in U and needs a smaller scale. The
        // factors only condition the interval solve; neither is a tolerance.
        var factor = straight ? 2048d : 128d;
        if (!Scale(chord.First, firstSeed, straight || !firstCylinder, out var a, out var seedA) ||
            !Scale(chord.Second, secondSeed, straight || !secondCylinder, out var b, out var seedB))
            return null;
        var conditioned = new ChamferSurface3d(a, b, chord.Leader, seedA, seedB, chord.Sizes, chord.Domain.U, chord.Tolerance);
        // Use the existing interval Newton and rational Bernstein bounds on
        // every cell. Failure or exhaustion cannot certify a sampled fit.
        return CertifyRoundSpans(conditioned, map, tolerance, null, remaining: 16384);

        static bool IsCylinder(RollingBallSupport support) => support.SplineKind == RollingBallSplineKind.Cylinder &&
            support.Surface is BSplineSurface { DegreeU: 2, DegreeV: 1, ControlPointCountV: 2, ControlPointCountU: <= 17 } form &&
            IsClamped(form.KnotsU, form.DegreeU, form.ControlPointCountU) &&
            IsClamped(form.KnotsV, form.DegreeV, form.ControlPointCountV);

        static bool IsRim(RollingBallSupport support)
        {
            if (support.Surface is not HomogeneousBSplineSurface { DegreeU: 2, DegreeV: 2, ControlPoints.Length: <= 128 } rim)
                return false;
            foreach (var pole in rim.ControlPoints)
                if (!(pole.Weight > 0))
                    return false;
            return true;
        }

        bool Scale(RollingBallSupport support, BSplineCurve2d seed, bool apply,
            out RollingBallSupport target, out BSplineCurve2d mapped)
        {
            target = support;
            mapped = seed;
            if (!apply)
                return true;
            var cylinder = support.Surface as BSplineSurface;
            var rim = support.Surface as HomogeneousBSplineSurface;
            var knots = cylinder is null ? rim!.KnotsU.ToArray() : cylinder.KnotsU.ToArray();
            var controls = seed.ControlPoints.ToArray();
            var box = Bounds2d.Empty;
            foreach (var p in controls)
                box = box.Include(p);
            if (!(box.Height > 0 && double.IsFinite(box.Height) && box.Width * factor < box.Height &&
                box.Min.X > knots[2] && box.Max.X < knots[^3]))
                return false;
            // Stay strictly inside a single angular span, well clear of the
            // one-sided seed snapping bands in the original coordinates.
            var span = SplineBasis.FindSpan(knots, 2, box.Min.X);
            var lo = knots[span];
            var hi = knots[span + 1];
            var margin = Math.Max((hi - lo) / 128, 1e-7 * (1 + Math.Max(Math.Abs(lo), Math.Abs(hi))));
            if (!(box.Min.X - lo > margin && hi - box.Max.X > margin))
                return false;

            // A positive binary dilation of both knot and seed abscissae
            // preserves the basis ratios, branch and unit normal. Require an
            // exact round trip even for numbers near the floating-point limits.
            for (var i = 0; i < knots.Length; i++)
            {
                var value = knots[i] * factor;
                if (!double.IsFinite(value) || value / factor != knots[i])
                    return false;
                knots[i] = value;
            }
            for (var i = 0; i < controls.Length; i++)
            {
                var value = controls[i].X * factor;
                if (!double.IsFinite(value) || value / factor != controls[i].X)
                    return false;
                controls[i] = new(value, controls[i].Y);
            }

            mapped = new(seed.Degree, controls, seed.Knots);
            if (cylinder != null)
            {
                try
                {
                    var form = new BSplineSurface(cylinder.DegreeU, cylinder.DegreeV, cylinder.ControlPoints,
                        knots, cylinder.KnotsV, cylinder.Weights);
                    target = RollingBallSupport.FromSplineForm(form, support.SignedOffset, support.SplineKind);
                }
                catch (Exception error) when (error is ArithmeticException or ArgumentException)
                {
                    return false;
                }
            }
            else
                target = new(new HomogeneousBSplineSurface(rim!.DegreeU, rim.DegreeV, rim.ControlPoints, knots, rim.KnotsV),
                    support.SignedOffset);
            return true;
        }
    }
}
