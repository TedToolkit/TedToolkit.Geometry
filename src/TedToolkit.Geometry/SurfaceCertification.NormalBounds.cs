// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the normal enclosure in SolidCore's query/tangent_edge.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceCertification
{
    internal static bool TryEncloseNormal(ISurface3d surface, RoundedInterval u, RoundedInterval v,
        bool reversed, out RoundedVector3d normal, bool normalize = true, bool includeBothLimits = false)
    {
        normal = default;
        if (!(double.IsFinite(u.Low) && double.IsFinite(u.High) && double.IsFinite(v.Low) && double.IsFinite(v.High) &&
              u.Low <= u.High && v.Low <= v.High))
            return false;
        if (surface is PlanarSurface3d plane)
            return ReadNormal(new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV)), out normal);
        if (surface is not BSplineSurface spline)
            return false;

        var bounds = spline.ActiveSurfaceBounds;
        u = new(bounds.U.Clamp(u.Low), bounds.U.Clamp(u.High));
        v = new(bounds.V.Clamp(v.Low), bounds.V.Clamp(v.High));
        var (firstU, lastU) = Spans(spline.KnotsU, spline.DegreeU, u, includeBothLimits);
        var (firstV, lastV) = Spans(spline.KnotsV, spline.DegreeV, v, includeBothLimits);
        var found = false;
        var enclosure = default(RoundedVector3d);
        for (var i = firstU; i <= lastU; i++)
        {
            if (spline.KnotsU[i] == spline.KnotsU[i + 1])
                continue;
            var pieceU = ClipToSpan(spline.KnotsU, i, u);
            for (var j = firstV; j <= lastV; j++)
            {
                if (spline.KnotsV[j] == spline.KnotsV[j + 1])
                    continue;
                var pieceV = ClipToSpan(spline.KnotsV, j, v);
                if (!TryReadJet(spline.KnotsU, spline.KnotsV, spline.DegreeU, spline.DegreeV, spline.ControlPoints,
                        spline.Weights, [], pieceU, pieceV, i, j, firstPartials: true, out var jet) ||
                    !ReadNormal(jet.Tangent(jet.U).Cross(jet.Tangent(jet.V)), out var piece))
                    return false;
                enclosure = found ? new(enclosure.X.Hull(piece.X), enclosure.Y.Hull(piece.Y), enclosure.Z.Hull(piece.Z)) : piece;
                found = true;
            }
        }
        normal = enclosure;
        return found;

        bool ReadNormal(RoundedVector3d cross, out RoundedVector3d direction)
        {
            if (normalize)
                return TryNormalizeEnclosure(cross, reversed, out direction);
            direction = reversed ? default(RoundedVector3d) - cross : cross;
            return direction.IsFinite;
        }

        static (int First, int Last) Spans(ReadOnlySpan<double> knots, int degree, RoundedInterval range, bool bothLimits)
        {
            var first = SplineBasis.FindSpan(knots, degree, range.Low, SplineKnotSide.Left);
            var last = range.Low == range.High && !bothLimits
                ? first : SplineBasis.FindSpan(knots, degree, range.High, SplineKnotSide.Right);
            return (first, last);
        }

        static RoundedInterval ClipToSpan(ReadOnlySpan<double> knots, int span, RoundedInterval range) =>
            new(Math.Max(range.Low, knots[span]), Math.Min(range.High, knots[span + 1]));
    }

    private static bool TryNormalizeEnclosure(RoundedVector3d cross, bool reversed, out RoundedVector3d unit)
    {
        unit = default;
        var length = cross.Length();
        if (!(length.Low > 0 && double.IsFinite(length.High)))
            return false;
        unit = reversed ? cross / new RoundedInterval(-length.High, -length.Low) : cross / length;
        return unit.IsFinite;
    }
}
