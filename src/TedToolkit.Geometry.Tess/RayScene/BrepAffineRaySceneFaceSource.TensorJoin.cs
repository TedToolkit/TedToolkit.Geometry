// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/ray/face.rs::{side_lift, corner_lift} and
// solidcore-kernel/src/eval/ray_tensor.rs::curve_value.

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private static EnclosedPoint? LiftTensorJoin(TensorChart surface, UvPoint first, UvPoint last, ref ulong work)
    {
        if (!first.IsFinite || !last.IsFinite)
            return null;

        // A side connector must fit in one retained span of the boundary row.
        var box = first.Hull(last);
        Span<TensorControl> scratch = stackalloc TensorControl[1 + Math.Max(surface.DegreeU, surface.DegreeV)];
        var matchedSide = false;
        for (var axis = 0; axis < 2 && !matchedSide; axis++)
        {
            var fixedValue = axis == 0 ? box.U : box.V;
            if (fixedValue.Low != fixedValue.High)
                continue;
            var across = axis == 0 ? surface.U : surface.V;
            int side;
            if (fixedValue.Low == across[0].Low)
                side = across[0].Start;
            else if (fixedValue.Low == across[^1].High)
                side = across[^1].Start + (axis == 0 ? surface.DegreeU : surface.DegreeV);
            else
                continue;

            var spans = axis == 0 ? surface.V : surface.U;
            var range = axis == 0 ? box.V : box.U;
            RequireWork(ref work, (ulong)spans.Length);
            foreach (var span in spans)
            {
                if (range.Low < span.Low || span.High < range.High)
                    continue;
                // Once a span matches, failed normalization or projection goes straight to corner_lift.
                matchedSide = true;
                if (JoinParameter(span, range) is not { } unit)
                    break;
                var count = 1 + (axis == 0 ? surface.DegreeV : surface.DegreeU);
                RequireWork(ref work, (ulong)count);
                var start = axis == 0 ? span.Start * surface.Stride + side : side * surface.Stride + span.Start;
                var step = axis == 0 ? surface.Stride : 1;
                for (var i = 0; i < count; i++)
                    scratch[i] = surface.Grid[start + i * step];
                if (JoinPoint(TensorJoinCurveValue(scratch[..count], unit, ref work)) is { } lift)
                    return lift;
                break;
            }
        }

        // Either endpoint may be the exact corner. Bound the full connector in that corner's cell.
        var nu = surface.DegreeU + 1;
        var nv = surface.DegreeV + 1;
        var row = scratch[..nu];
        Span<TensorControl> column = stackalloc TensorControl[nv];
        for (var end = 0; end < 2; end++)
        {
            var corner = end == 0 ? first : last;
            if (LocateCorner(surface.U, corner.U, box.U) is not { } u ||
                LocateCorner(surface.V, corner.V, box.V) is not { } v)
                continue;
            RequireWork(ref work, (ulong)(nu * nv));
            for (var j = 0; j < nv; j++)
            {
                surface.Grid.AsSpan((v.Start + j) * surface.Stride + u.Start, nu).CopyTo(row);
                column[j] = TensorJoinCurveValue(row, u.Unit, ref work);
            }
            return JoinPoint(TensorJoinCurveValue(column, v.Unit, ref work));
        }
        return null;

        static (int Start, I Unit)? LocateCorner(TensorSpan[] spans, I corner, I range)
        {
            if (corner.Low != corner.High)
                return null;
            if (corner.Low != spans[0].Low && corner.Low != spans[^1].High)
                return null;
            var span = corner.Low == spans[0].Low ? spans[0] : spans[^1];
            if (range.Low < span.Low || range.High > span.High)
                return null;
            // Rust f64::EPSILON is the spacing above 1.0.
            return JoinParameter(span, range) is { } unit && unit.High - unit.Low <= 16 * (Math.BitIncrement(1d) - 1)
                ? (span.Start, unit) : null;
        }

        static I? JoinParameter(TensorSpan span, I range)
        {
            var low = I.Point(span.Low);
            var unit = (range - low) / (I.Point(span.High) - low);
            return unit.IsFinite ? unit.Intersect(I.Unit) : null;
        }

        static EnclosedPoint? JoinPoint(TensorControl p) =>
            p.Weight.IsFinite && p.Weight.Low > 0
                ? new EnclosedPoint(p.Numerator.X / p.Weight, p.Numerator.Y / p.Weight, p.Numerator.Z / p.Weight)
                : null;
    }

    private static TensorControl TensorJoinCurveValue(Span<TensorControl> controls, I parameter, ref ulong work)
    {
        var cost = parameter.Low == parameter.High ? 16UL : 32UL;
        RequireWork(ref work, cost * (ulong)(controls.Length * (controls.Length - 1)));
        for (var n = controls.Length; n > 1; n--)
        for (var i = 0; i + 1 < n; i++)
            controls[i] = controls[i].Blend(controls[i + 1], parameter);
        return controls[0];
    }
}
