// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the polar output of SmBSplineSurface::CalculateBoundingBox and N_SrfIsFlatCheap in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Estimates the angular range of the surface normals using samples and control-net directions.</summary>
    /// <param name="domain">The active subrectangle to sample, or null for the whole active rectangle.</param>
    /// <param name="orientationHint">An optional polar basis from which to choose a rotation axis.</param>
    /// <returns>The estimated range, or an empty enclosure if no direction is available.</returns>
    /// <remarks>For general splines, the estimate includes control-net directions from the entire surface.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is outside the active domain.</exception>
    /// <exception cref="ArithmeticException">A sample position exceeds the finite coordinate range.</exception>
    public PolarBox3d GetNormalDirectionBounds(Bounds2d? domain = null, PolarBox3d? orientationHint = null)
    {
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        var box = PolarBox3d.Empty;
        var trial = PolarBox3d.Empty;
        Vector3d? axis = null;
        if (orientationHint is { } hint && hint.TryGetBasis(out _, out var first, out var second))
            axis = hint.AngleBounds.Width > hint.AngleBounds.Height ? second : first;

        var center = Sample(.5, .5);
        if (DegreeU == 1 && DegreeV == 1 && ControlPoints.Length == 4 && center != default && IsFlatBilinearNet())
            return box.Include(center);

        if (IsSimpleNormalPatch(DegreeU, KnotsU.Length) && IsSimpleNormalPatch(DegreeV, KnotsV.Length) &&
            (DegreeU != 2 || DegreeV != 2))
        {
            var minMin = Sample(0, 0);
            var maxMin = Sample(1, 0);
            var maxMax = Sample(1, 1);
            var minMax = Sample(0, 1);
            // The average corner normal sets the pole of a simple curved patch.
            Include(minMin.Add(maxMin).Add(maxMax).Add(minMax).Scale(.25));
            Include(Sample(0, .5));
            Include(Sample(1, .5));
            Include(Sample(.5, 0));
            Include(Sample(.5, 1));
            Include(minMin);
            Include(maxMin);
            Include(maxMax);
            Include(minMax);
            Include(center);
        }
        else
        {
            Include(center);
            Include(Sample(1, .5));
            Include(Sample(.5, 1));
            var epsilon = ScaledNumber.From(SurfaceEffectiveZero);
            var controls = ControlPoints;
            for (var i = 0; i < ControlPointCountU; i++)
                for (var j = 0; j < ControlPointCountV; j++)
                {
                    var index = i * ControlPointCountV + j;
                    var point = controls[index];
                    var backwardV = j > 0 ? PositionOffset(point, controls[index - 1]) : default;
                    var forwardV = j + 1 < ControlPointCountV ? PositionOffset(controls[index + 1], point) : default;
                    if (i > 0)
                        IncludeCrosses(PositionOffset(point, controls[index - ControlPointCountV]), backwardV, forwardV, epsilon);
                    if (i + 1 < ControlPointCountU)
                        IncludeCrosses(PositionOffset(controls[index + ControlPointCountV], point), backwardV, forwardV, epsilon);
                }
        }

        return trial.Kind != PolarBoxKind.Empty && trial.SolidAngle < box.SolidAngle - SurfaceEffectiveZero ? trial : box;

        Vector3d Sample(double u, double v)
        {
            var sideU = u == 1 && bounds.U.Length > 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var sideV = v == 1 && bounds.V.Length > 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
            return TryEvaluateNormalCore(bounds.U.Evaluate(u), bounds.V.Evaluate(v), sideU, sideV, out var normal) ? normal : default;
        }

        void Include(Vector3d direction)
        {
            box = box.Include(direction);
            if (axis is { } seed)
                trial = trial.Include(direction, seed);
        }

        void IncludeCrosses(ScaledVector3d u, ScaledVector3d backward, ScaledVector3d forward, ScaledNumber epsilon)
        {
            IncludeCross(u.Cross(backward), epsilon);
            IncludeCross(u.Cross(forward), epsilon);
        }

        void IncludeCross(ScaledVector3d cross, ScaledNumber epsilon)
        {
            var length = cross.Length;
            if (IsShorter(length, epsilon))
                return;
            var raw = cross.ToVector();
            Include(double.IsFinite(raw.LengthSquared) ? raw : cross.Unit(length));
        }
    }

    private static bool IsSimpleNormalPatch(int degree, int knotCount) => degree <= 2 && knotCount <= 2 * degree + 2;

    private bool IsFlatBilinearNet()
    {
        var points = ControlPoints;
        var closure = ScaledNumber.From(1e-7);
        if ((PositionOffset(points[2], points[0]).Length.MagnitudeWithin(closure) &&
             PositionOffset(points[3], points[1]).Length.MagnitudeWithin(closure)) ||
            (PositionOffset(points[1], points[0]).Length.MagnitudeWithin(closure) &&
             PositionOffset(points[3], points[2]).Length.MagnitudeWithin(closure)))
            return false;

        var (u, v) = ReadControlNetChords(points);
        var cross = u.Cross(v);
        var length = cross.Length;
        if (IsShorter(length, closure.Multiply(ScaledNumber.From(16))))
            return false;

        var normal = ScaledVector3d.From(cross.Unit(length));
        var p01 = PositionOffset(points[1], points[0]).Dot(normal);
        var p10 = PositionOffset(points[2], points[0]).Dot(normal);
        var p11 = PositionOffset(points[3], points[0]).Dot(normal);
        var mean = p01.Add(p10).Add(p11).Multiply(ScaledNumber.From(.25));
        var flatness = ScaledNumber.From(1e-4);
        return mean.MagnitudeWithin(flatness) && p01.Subtract(mean).MagnitudeWithin(flatness) &&
            p10.Subtract(mean).MagnitudeWithin(flatness) && p11.Subtract(mean).MagnitudeWithin(flatness);
    }
}
