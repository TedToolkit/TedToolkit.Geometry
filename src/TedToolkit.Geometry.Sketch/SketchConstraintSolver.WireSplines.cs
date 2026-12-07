// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wire reconstruction in SolidCraft's wire.rs and geom/catmull_rom.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const int MaximumWireSplinePoints = 500;
    private const int WireSamplesPerSpan = 24;

    private static BSplineCurve[] ValidateWireSplines(WireSolveRequest3d request, CancellationToken cancellationToken)
    {
        var result = new BSplineCurve[request.Splines.Length];
        Span<Point3d> sites = request.Splines.IsEmpty ? [] : stackalloc Point3d[MaximumWireSplinePoints];
        for (var index = 0; index < request.Splines.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var spline = request.Splines[index];
            if (spline.Points.IsDefaultOrEmpty || spline.Points.Length is < 3 or > MaximumWireSplinePoints ||
                spline.ControlDegree is < 1 or > 9 || (uint)spline.Points[0] >= (uint)request.Points.Length)
                throw new ArgumentOutOfRangeException(nameof(request), "A wire spline needs three to 500 points and a supported degree.");

            var space = WirePointSpace(request.PointSpaces, spline.Points[0]);
            for (var point = 0; point < spline.Points.Length; point++)
            {
                var address = spline.Points[point];
                if ((uint)address >= (uint)request.Points.Length || WirePointSpace(request.PointSpaces, address) != space)
                    throw new ArgumentOutOfRangeException(nameof(request), "A wire spline needs valid points from one coordinate space.");
                sites[point] = request.Points[address];
            }

            result[index] = BuildWireSpline(sites[..spline.Points.Length], spline.ControlDegree, cancellationToken) ??
                throw new ArgumentOutOfRangeException(nameof(request), "The spline has coincident neighbors or samples outside the spatial range.");
        }

        return result;
    }

    private static BSplineCurve? BuildWireSpline(ReadOnlySpan<Point3d> fit, int? controlDegree, CancellationToken cancellationToken)
    {
        for (var index = 1; index < fit.Length; index++)
            if (WireOffset(fit[index], fit[index - 1]).Length < WireMinimumSegmentLength)
                return null;

        var curve = controlDegree is { } degree ? BuildControlWireSpline(fit, Math.Min(degree, fit.Length - 1))
            : BuildFitWireSpline(fit);

        var start = curve.DomainStart;
        foreach (var end in curve.Knots[curve.Degree..(curve.ControlPoints.Length + 1)])
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (end <= start)
                continue;

            for (var sample = 1; sample <= WireSamplesPerSpan; sample++)
            {
                var parameter = sample == WireSamplesPerSpan ? end : start + (end - start) * sample / WireSamplesPerSpan;
                if (!IsWirePosition(curve.Evaluate(parameter)))
                    return null;
            }

            start = end;
        }

        return curve;
    }

    private static BSplineCurve BuildControlWireSpline(ReadOnlySpan<Point3d> controls, int degree)
    {
        var spans = controls.Length - degree;
        var knots = new double[controls.Length + degree + 1];
        for (var span = 1; span < spans; span++)
            knots[degree + span] = (double)span / spans;
        knots.AsSpan(controls.Length).Fill(1);
        return new(degree, controls, knots);
    }

    private static BSplineCurve BuildFitWireSpline(ReadOnlySpan<Point3d> fit)
    {
        var spans = fit.Length - 1;
        var controls = new Point3d[3 * spans + 1];
        var knots = new double[controls.Length + 4];
        var closed = fit.Length > 3 && WireOffset(fit[0], fit[^1]).Length < WireMinimumSegmentLength;
        controls[0] = fit[0];
        var time = 0d;
        for (var span = 0; span < spans; span++)
        {
            var start = fit[span];
            var end = fit[span + 1];
            var chord = WireOffset(end, start);
            // The missing open-end neighbor is reflected. At a closed seam its
            // chord instead comes from the fit point on the other side.
            var before = span > 0 ? WireOffset(start, fit[span - 1]) : closed ? WireOffset(start, fit[^2]) : chord;
            var after = span + 2 < fit.Length ? WireOffset(fit[span + 2], end) : closed ? WireOffset(fit[1], end) : chord;
            var h = Math.Sqrt(chord.Length);
            var a = Math.Max(1e-9, Math.Sqrt(before.Length));
            var b = Math.Max(1e-9, Math.Sqrt(after.Length));
            var index = 3 * span;

            // Convert the centripetal endpoint derivatives to Bézier handles on
            // this span. Interior knots preserve the original span durations.
            controls[index + 1] = Offset(start, before, h * h / (3 * a * (a + h)), chord, a / (3 * (a + h)));
            controls[index + 2] = Offset(end, chord, -b / (3 * (h + b)), after, -h * h / (3 * b * (h + b)));
            controls[index + 3] = end;
            time += h;
            knots.AsSpan(index + 4, span == spans - 1 ? 4 : 3).Fill(time);
        }

        for (var index = 4; index < knots.Length; index++)
            knots[index] /= time;
        return new(3, controls, knots);

        static Point3d Offset(Point3d point, Vector3d a, double firstScale, Vector3d b, double secondScale) =>
            new(point.X + a.X * firstScale + b.X * secondScale,
                point.Y + a.Y * firstScale + b.Y * secondScale,
                point.Z + a.Z * firstScale + b.Z * secondScale);
    }
}
