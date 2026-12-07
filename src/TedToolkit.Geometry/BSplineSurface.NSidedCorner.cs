// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts corner_blend_n in SolidCore's nurbs/b_spline_surface_n_lib/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Fills a supported corner loop of five or more sides with a fan of spline patches.</summary>
    /// <param name="sides">Spatial boundaries ordered head to tail, each with a UV trace in the same direction.</param>
    /// <param name="approximationTolerance">The positive model-space tolerance for the boundaries and endpoint joins.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels boundary preparation and field fitting.</param>
    /// <returns>One patch per loop vertex in input boundary order.</returns>
    /// <remarks>The fitted transverse fields follow the adjacent tangent planes. Face-side marks are used by the
    /// four-sided Coons constructor. In a fan, the supports participate equally.</remarks>
    /// <exception cref="ArgumentException">A boundary is missing its support, or consecutive boundaries fail to meet.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is outside its accepted range.</exception>
    /// <exception cref="ArithmeticException">A usable endpoint tangent plane or finite fit cannot be computed.</exception>
    /// <exception cref="OperationCanceledException">The construction was canceled.</exception>
    public static BSplineSurface[] CreateNSidedCornerPatches(ReadOnlySpan<CoonsCornerSide> sides,
        double approximationTolerance = 1e-6, double tangencyToleranceRadians = CoonsCornerResolution,
        CancellationToken cancellationToken = default) =>
        BuildSupportedCornerFan(sides, approximationTolerance, tangencyToleranceRadians, cancellationToken).Patches;

    internal static (BSplineSurface[] Patches, NSidedPatchCenter Center, BSplineCurve[] Boundaries) BuildSupportedCornerFan(
        ReadOnlySpan<CoonsCornerSide> sides, double approximationTolerance, double tangencyToleranceRadians,
        CancellationToken cancellationToken)
    {
        if (sides.Length < 5)
            throw new ArgumentException("A supported patch fan requires at least five boundaries.", nameof(sides));
        if (!(approximationTolerance > 0 && double.IsFinite(approximationTolerance)))
            throw new ArgumentOutOfRangeException(nameof(approximationTolerance));
        if (!IsCoonsTolerance(tangencyToleranceRadians))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));

        var count = sides.Length;
        var edges = new BSplineCurve[count];
        var traces = new CurveOnSurface[count];
        var start = new FanCornerEnd[count];
        var end = new FanCornerEnd[count];
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sides[i].Support is null)
                throw new ArgumentException("Every fan boundary must have a support and a UV trace.", nameof(sides));
            var prepared = ReadCornerSide(sides[i], approximationTolerance, cancellationToken);
            edges[i] = prepared.Boundary;
            traces[i] = prepared.Trace!;
            start[i] = ReadFanCornerEnd(edges[i], traces[i], 0);
            end[i] = ReadFanCornerEnd(edges[i], traces[i], 1);
        }
        for (var i = 0; i < count; i++)
            _ = CoonsCorner(end[i].Position, start[(i + 1) % count].Position, approximationTolerance);

        var fields = new BSplineCurve?[count];
        var sign = 1d;
        bool? reverseFields = null;
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var previous = PreviousPatchFanSide(i, count);
            var next = (i + 1) % count;
            var precedingSign = end[previous].Normal.Dot(start[i].Normal) > 0 ? sign : -sign;
            var followingSign = start[next].Normal.Dot(end[i].Normal) > 0 ? sign : -sign;
            var crossAtStart = start[i].Normal.Cross(start[i].Tangent).Scale(sign);
            var crossAtEnd = end[i].Normal.Cross(end[i].Tangent).Scale(sign);
            reverseFields ??= ReadFanFieldSense(traces[i].Surface, start[i].Uv, end[i].Uv, crossAtStart);

            var first = InterpolateFanTangent(
                ReadFanCrossTangent(traces[previous].Surface, end[previous], end[previous].Normal.Cross(end[previous].Tangent).Scale(precedingSign)),
                ReadFanCrossTangent(traces[i].Surface, start[i], crossAtStart));
            var last = InterpolateFanTangent(
                ReadFanCrossTangent(traces[i].Surface, end[i], crossAtEnd),
                ReadFanCrossTangent(traces[next].Surface, start[next], start[next].Normal.Cross(start[next].Tangent).Scale(followingSign)));
            var field = new SurfaceTangentField3d(traces[i], first, last);
            var cuts = edges[i].Knots.ToArray().Distinct().ToArray();
            fields[i] = CurveApproximation.ApproximateTangentField(field, tangencyToleranceRadians, cuts);
            sign = followingSign;
        }

        if (reverseFields == true)
            for (var i = 0; i < fields.Length; i++)
                fields[i] = FlipPatchFanField(fields[i]!);
        cancellationToken.ThrowIfCancellationRequested();
        // The native corner path supplies its numeric tolerance to a fitter whose
        // internal directional comparison expects degrees.
        var fitAngle = Math.Min(Math.PI, tangencyToleranceRadians * (Math.PI / 180));
        var (patches, center) = BuildNSidedPatch(edges, fitAngle, fields, null, approximationTolerance, limitRadialFields: true);
        return (patches, center, edges);
    }

    private static FanCornerEnd ReadFanCornerEnd(BSplineCurve curve, CurveOnSurface trace, double t)
    {
        var uv = trace.EvaluateUv(t);
        var (position, tangent) = curve.EvaluateWithDerivative(t);
        if (!trace.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal))
            throw new ArithmeticException("The support has no tangent plane at the boundary endpoint.");
        return new(position, uv, tangent, normal);
    }

    private static Vector3d ReadFanCrossTangent(BSplineSurface surface, FanCornerEnd at, Vector3d direction) =>
        surface.TryEvaluateNormalSection(at.Uv.X, at.Uv.Y, direction, out var section) ? section.Tangent :
        throw new ArithmeticException("The boundary endpoint has no cross-tangent.");

    private static Vector3d InterpolateFanTangent(Vector3d a, Vector3d b) => a.Add(b).Scale(.5);

    private static bool? ReadFanFieldSense(BSplineSurface surface, Point2d start, Point2d end, Vector3d cross)
    {
        var domain = surface.ActiveSurfaceBounds;
        var tolerance = Math.Min(domain.Width, domain.Height) / 1000;
        var normalSide =
            Near(start.X, end.X, domain.Min.X) ? SurfaceBoundarySides.MinimumU :
            Near(start.Y, end.Y, domain.Min.Y) ? SurfaceBoundarySides.MinimumV :
            Near(start.X, end.X, domain.Max.X) ? SurfaceBoundarySides.MaximumU :
            Near(start.Y, end.Y, domain.Max.Y) ? SurfaceBoundarySides.MaximumV : SurfaceBoundarySides.None;
        if (normalSide == SurfaceBoundarySides.None)
            return null;
        var (_, du, dv) = surface.EvaluateWithDerivatives(start.X, start.Y);
        var inward = normalSide switch
        {
            SurfaceBoundarySides.MinimumU => du,
            SurfaceBoundarySides.MinimumV => dv,
            SurfaceBoundarySides.MaximumU => du.Scale(-1),
            _ => dv.Scale(-1),
        };
        return cross.Dot(inward) < 0;

        bool Near(double a, double b, double boundary) =>
            Math.Abs(a - boundary) <= tolerance && Math.Abs(b - boundary) <= tolerance;
    }

    private readonly record struct FanCornerEnd(Point3d Position, Point2d Uv, Vector3d Tangent, Vector3d Normal);
}
