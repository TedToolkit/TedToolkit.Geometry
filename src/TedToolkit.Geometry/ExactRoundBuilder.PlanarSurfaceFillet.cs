// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts api::surface_surface_fillet, session/surface.rs and SurfaceSurfaceFs::setup_offset_extension on affine charts.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Builds the constant-radius round between two bounded affine spline surfaces with the specified signed offsets.</summary>
    /// <remarks>The two original offset patches must intersect along a segment. Each nonperiodic chart is then extended
    /// by half its width at both ends, as in the maximal free-surface fillet. The result is an independent untrimmed round sheet.</remarks>
    public static bool TryCreatePlanarSurfaceFillet(BSplineSurface first, BSplineSurface second, double firstOffset,
        double secondOffset, double tolerance, RoundSectionArcOptions sections, [NotNullWhen(true)] out Brep? sheet,
        CancellationToken cancellationToken = default) =>
        TryCreatePlanarFillet(first, second, firstOffset, secondOffset, tolerance, sections, out sheet, cancellationToken);

    /// <summary>Builds the maximal ruled fillet between the offset contact lines of two bounded affine spline surfaces.</summary>
    /// <remarks>Its straight sections join the two contacts. Each support takes its own nonzero signed offset.</remarks>
    public static bool TryCreateLinearPlanarSurfaceFillet(BSplineSurface first, BSplineSurface second, double firstOffset,
        double secondOffset, double tolerance, [NotNullWhen(true)] out Brep? sheet, CancellationToken cancellationToken = default) =>
        TryCreatePlanarFillet(first, second, firstOffset, secondOffset, tolerance, null, out sheet, cancellationToken);

    private static bool TryCreatePlanarFillet(BSplineSurface first, BSplineSurface second, double firstOffset,
        double secondOffset, double tolerance, RoundSectionArcOptions? circular, [NotNullWhen(true)] out Brep? sheet,
        CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!double.IsFinite(firstOffset) || firstOffset == 0)
            throw new ArgumentOutOfRangeException(nameof(firstOffset));
        if (!double.IsFinite(secondOffset) || secondOffset == 0)
            throw new ArgumentOutOfRangeException(nameof(secondOffset));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        sheet = null;
        if ((circular.HasValue && Math.Abs(Math.Abs(firstOffset) - Math.Abs(secondOffset)) > 1e-8) ||
            !AffineSurfaceChart.TryCreate(first, out var a) || !AffineSurfaceChart.TryCreate(second, out var b) ||
            a.Resolution > tolerance || b.Resolution > tolerance)
            return false;
        // Keep the plane equations and clipping in the same local coordinates. A large
        // common translation otherwise moves the intersection of nearly parallel planes.
        var toWorld = a.Frame.Origin.OffsetFrom(default);
        var toLocal = toWorld.Scale(-1);
        a = a with { Frame = a.Frame.Translate(toLocal) };
        b = b with { Frame = b.Frame.Translate(toLocal) };
        var n1 = a.Frame.ZAxis;
        var n2 = b.Frame.ZAxis;
        var p1 = new Plane3d(a.Frame.Origin.Along(n1, firstOffset), n1);
        var p2 = new Plane3d(b.Frame.Origin.Along(n2, secondOffset), n2);
        if (!p1.TryIntersect(p2, out var line, out _) ||
            !ReadSharedInterval(0, out _) || !ReadSharedInterval(.5, out var sweep))
            return false;

        var centerStart = line.Evaluate(sweep.Min);
        var centerEnd = line.Evaluate(sweep.Max);
        var firstStart = centerStart.Along(n1, -firstOffset);
        var firstEnd = centerEnd.Along(n1, -firstOffset);
        var secondStart = centerStart.Along(n2, -secondOffset);
        var secondEnd = centerEnd.Along(n2, -secondOffset);
        if (circular is null)
        {
            // Both contacts and both ends must remain distinct at the model's coordinate scale.
            Point3d[] corners = [firstStart.Along(toWorld, 1), firstEnd.Along(toWorld, 1),
                secondEnd.Along(toWorld, 1), secondStart.Along(toWorld, 1)];
            var resolution = Math.Max(Math.Max(a.Resolution, b.Resolution), CertifiedGeometry.Gamma(32) * corners.Max(p => p.MaximumMagnitude));
            for (var i = 0; i < corners.Length; i++)
                if (!corners[i].IsFinite || corners[i].OffsetFrom(corners[(i + 1) % corners.Length]).Length <= resolution)
                    return false;
            if (resolution > tolerance)
                return false;
            var form = BSplineSurface.CreateBilinear(firstStart, firstEnd, secondStart, secondEnd);
            sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).Translate(toWorld);
            return true;
        }
        var rails = new RebuiltRoundRails(new LineSegment3d(centerStart, centerEnd).ToBSplineCurve(),
            new LineSegment3d(firstStart, firstEnd).ToBSplineCurve(), new LineSegment3d(secondStart, secondEnd).ToBSplineCurve(),
            RailUv(a, firstStart, firstEnd), RailUv(b, secondStart, secondEnd));
        if (!TryCreateRebuiltRoundSheet(rails, tolerance, circular.Value, out var localSheet, cancellationToken: cancellationToken))
            return false;
        sheet = localSheet.Translate(toWorld);
        return true;

        bool ReadSharedInterval(double extension, out ParameterInterval shared)
        {
            shared = default;
            return Clip(a, firstOffset, extension, out var firstRange) && Clip(b, secondOffset, extension, out var secondRange) &&
                firstRange.TryIntersect(secondRange, out shared) && shared.Length > 0 && double.IsFinite(shared.Length);
        }

        bool Clip(AffineSurfaceChart chart, double offset, double extension, out ParameterInterval range)
        {
            var bounds = new Bounds2d(chart.U, chart.V).ExpandRelative(extension);
            var localV = line.Direction.Dot(chart.Frame.YAxis) / chart.AlongV;
            var localU = (line.Direction.Dot(chart.Frame.XAxis) - chart.AcrossV * localV) / chart.AlongU;
            var uvDirection = new Vector2d(localU * chart.U.Length, localV * chart.V.Length);
            var contact = line.Origin.Along(chart.Frame.ZAxis, -offset);
            return bounds.TryIntersectLine(chart.ParametersOf(contact), uvDirection, out range, 0);
        }

        static BSplineCurve2d RailUv(AffineSurfaceChart chart, Point3d start, Point3d end) =>
            new(1, [chart.ParametersOf(start), chart.ParametersOf(end)], [0, 0, 1, 1]);
    }
}
