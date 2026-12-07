// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the rail-constrained path of N_CreateSweepScale and N_CreateSkinSrfBoundaryContinuity,
// USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed record SweepRail(BSplineCurve Curve, bool AtStart);

    private static void ValidateSweepGuide(BSplineCurve profile, double parameter)
    {
        if (!(profile.DomainStart <= parameter && parameter <= profile.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(SurfaceSweepOptions.TrajectorySectionParameter),
                "The sweep guide site must lie on the section.");
        var scale = 0d;
        foreach (var control in profile.ControlPoints)
            scale = Math.Max(scale, control.MaximumMagnitude);
        var point = profile.Evaluate(parameter);
        if (point.MaximumMagnitude > 32 * Math.ScaleB(scale, -52))
            throw new ArgumentException("The section must pass through its local origin at the sweep guide site.",
                nameof(SurfaceSweepOptions.TrajectorySectionParameter));
    }

    private static BSplineSurface FitGuidedSweepPiece(BSplineCurve profile, SweepPathPiece piece, SweepFrameSequence frames,
        BSplineCurve? scale, BSplineCurve? normalField, int degree, double tolerance, double parameter)
    {
        if (parameter == profile.DomainStart || parameter == profile.DomainEnd)
            return FitSweepPiece(profile, piece, frames, scale, normalField, degree, tolerance,
                new(piece.Curve, parameter == profile.DomainStart));

        var (lower, upper) = profile.Split(parameter);
        var first = FitSweepPiece(lower, piece, frames, scale, normalField, degree, tolerance, new(piece.Curve, false));
        var second = FitSweepPiece(upper, piece, frames, scale, normalField, degree, tolerance, new(piece.Curve, true));
        return JoinSweepPatches([first.SwapUV(), second.SwapUV()], preserveParameters: true).SwapUV();
    }

    private static BSplineCurve SweepRailDenominator(BSplineCurve rail)
    {
        var controls = new Point3d[rail.Weights.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(rail.Weights[i], 0, 0);
        return new(rail.Degree, controls, rail.Knots);
    }

    private static BSplineSurface AttachSweepRail(BSplineSurface numerators, BSplineCurve profile, SweepRail guide)
    {
        var rail = guide.Curve.ElevateDegree(numerators.DegreeU);
        var sweep = numerators.CreateIsoCurveAtV(numerators.DomainV.Start);
        var (knots, edits) = BSplineCurve.PlanKnotAlignment([sweep, rail], numerators.DegreeU, tolerance: 0);
        if (edits[0].Insertions.Count != 0)
            numerators = numerators.InsertKnotsU(CollectionsMarshal.AsSpan(edits[0].Insertions));
        rail = rail.ApplyKnotAlignment(edits[1], knots, rational: false, nameof(guide));

        // Every transverse row shares the exact trajectory denominator. Keeping it in the
        // refined rail basis also preserves the denominator across a split at an interior guide.
        var points = new Point3d[numerators.ControlPoints.Length];
        var weights = rail.Weights.IsEmpty && profile.Weights.IsEmpty ? [] : new double[points.Length];
        var across = numerators.ControlPointCountV;
        var edge = guide.AtStart ? 0 : across - 1;
        for (var i = 0; i < numerators.ControlPointCountU; i++)
        {
            var weight = rail.Weights.IsEmpty ? 1d : rail.Weights[i];
            for (var j = 0; j < across; j++)
            {
                var index = i * across + j;
                var numerator = numerators.ControlPoints[index];
                points[index] = j == edge ? rail.ControlPoints[i] :
                    new(numerator.X / weight, numerator.Y / weight, numerator.Z / weight);
                if (!points[index].IsFinite)
                    throw new ArithmeticException("A guided sweep control exceeds the finite coordinate range.");
                if (weights.Length != 0)
                {
                    var product = weight * (profile.Weights.IsEmpty ? 1d : profile.Weights[j]);
                    if (!(product > 0 && double.IsFinite(product)))
                        throw new ArithmeticException("A guided sweep weight exceeds the positive finite range.");
                    weights[index] = product;
                }
            }
        }
        return new(numerators.DegreeU, numerators.DegreeV, points, knots, numerators.KnotsV, weights);
    }
}
