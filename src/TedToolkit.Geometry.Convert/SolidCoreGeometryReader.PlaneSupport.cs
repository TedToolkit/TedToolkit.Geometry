// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts procedural_blend/convert.rs::proved_plane and surface/implicit.rs::place_on.

using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private static void VerifyBlendPlane(BlendSupportKindRecord kind, SurfaceRecord form, JsonElement plane)
    {
        Fields(plane, ["origin", "x_axis", "y_axis", "uv_scale"]);
        Check(kind == BlendSupportKindRecord.Plane, "A native plane placement requires a plane support.");
        var frame = CoordinateConversion.ReadFrame(new FrameRecord(Point3(Member(plane, "origin")),
            Point3(Member(plane, "x_axis")), Point3(Member(plane, "y_axis"))));
        var scale = Point2(Member(plane, "uv_scale"));
        var x = frame.XAxis;
        var y = frame.YAxis;
        var roundoff = 8 * Math.ScaleB(1d, -52);
        Check(Math.Abs(Math.Sqrt(x.LengthSquared) - 1) <= roundoff && Math.Abs(Math.Sqrt(y.LengthSquared) - 1) <= roundoff &&
            Math.Abs(x.Dot(y)) <= roundoff && scale.X != 0 && scale.Y != 0,
            "A native plane support requires orthonormal axes and nonzero parameter scales.");

        // The stored NURBS remains the contact geometry. The placement must independently
        // agree with its plane and with its parameter map, including the signs of both scales.
        var spline = ExactRoundBuilder.ReadRoundSupportSpline(SurfaceConverter.ToKernel(form));
        Check(spline is not null && MatchesBlendPlane(spline, form as HomogeneousSplineSurfaceRecord, frame, scale),
            "The native support's plane does not agree with its spline form.");
    }

    private static bool MatchesBlendPlane(BSplineSurface spline, HomogeneousSplineSurfaceRecord? raw,
        Frame3d frame, Coordinate2 scale)
    {
        var p = spline.DegreeU;
        var q = spline.DegreeV;
        // A single clamped span already is the Bernstein net for lies_on. A multi-span form
        // needs separate coefficient bounds after Bézier decomposition.
        if (spline.ControlPointCountU != p + 1 || spline.ControlPointCountV != q + 1 ||
            spline.KnotsU[0] != spline.DomainU.Start || spline.KnotsU[^1] != spline.DomainU.End ||
            spline.KnotsV[0] != spline.DomainV.Start || spline.KnotsV[^1] != spline.DomainV.End)
            throw new NotSupportedException("A stored blend plane requires one clamped spline span per axis.");

        var weight = raw is null ? 1 : raw.Controls[0].Weight;
        if (!(weight > 0 && double.IsFinite(1 / weight)))
            return false;
        var normal = frame.XAxis.Cross(frame.YAxis);
        var origin = frame.Origin.OffsetFrom(default);
        var weightedOrigin = origin.Scale(weight);
        var size = Math.Sqrt(origin.LengthSquared);
        var absolute = 0d;
        var residual = 0d;
        var error = 0d;
        for (var i = 0; i < spline.ControlPoints.Length; i++)
        {
            if (raw is not null && raw.Controls[i].Weight != weight)
                return false;
            var point = spline.ControlPoints[i];
            var numerator = raw is null ? point.OffsetFrom(default) : CoordinateConversion.ReadVector(raw.Controls[i].Numerator);
            var relative = numerator.Subtract(weightedOrigin);
            absolute = Math.Max(absolute, Math.Max(relative.MaximumMagnitude,
                numerator.MaximumMagnitude + weightedOrigin.MaximumMagnitude));
            residual = Math.Max(residual, Math.Abs(relative.Dot(normal)));

            // Match the summation order of implicit.rs::greville and euclidean_net's reciprocal
            // multiplication. The Cartesian contact reader divides each component separately.
            var u = Greville(spline.KnotsU, i / (q + 1), p);
            var v = Greville(spline.KnotsV, i % (q + 1), q);
            var affine = frame.Origin.Along(frame.XAxis, u * scale.X).Along(frame.YAxis, v * scale.Y);
            var native = numerator.Scale(1 / weight);
            size = Math.Max(size, Math.Sqrt(native.LengthSquared));
            var delta = native.Subtract(affine.OffsetFrom(default));
            error = Math.Max(error, Math.Max(Math.Sqrt(delta.LengthSquared), point.OffsetFrom(affine).Length));
        }
        var planeBound = Gamma(4 * (p + 1) * (q + 1) + 16) * absolute;
        var mapBound = Gamma(8 + p + q) * size;
        return double.IsFinite(planeBound) && double.IsFinite(mapBound) && residual <= planeBound && error <= mapBound;

        static double Greville(ReadOnlySpan<double> knots, int index, int degree)
        {
            var sum = 0d;
            for (var i = 1; i <= degree; i++)
                sum += knots[index + i];
            return sum / degree;
        }

        static double Gamma(int count)
        {
            var product = count * Math.ScaleB(1d, -53);
            return product / (1 - product);
        }
    }
}
