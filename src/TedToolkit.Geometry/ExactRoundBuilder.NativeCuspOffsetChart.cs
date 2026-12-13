// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/{p1.rs,trace_reach.rs} for the ordinary regular Cone pair.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // A regular cylindrical direction is a straight ruling, a full turn,
    // or a circular arc. The caller has already retained the occurrence's
    // signed radii and mapped WR-609 directions into the actual chart.
    private static NativeCuspOffsetCarrier MakeNativeCuspOffsetCarrier(BSplineSurface basis, CylinderFaceLabel cylinder, double signedOffset,
        double extensionFactor, Brep.NativeCuspTraceReach reach, Brep.NativeCuspReachDirections directions,
        bool prepareReversedBoundary = false)
    {
        var domain = basis.ActiveSurfaceBounds;
        var u = domain.U.Midpoint;
        var v = domain.V.Midpoint;
        var first = ReadSize(domain.Width, basis.EvaluateWithDerivatives(domain.U.Min, v),
            basis.EvaluateWithDerivatives(domain.U.Max, v), alongU: true, directions.AcrossU, directions.AlongU,
            basis.IsPeriodic(SurfaceParameterAxis.U));
        var second = ReadSize(domain.Height, basis.EvaluateWithDerivatives(u, domain.V.Min),
            basis.EvaluateWithDerivatives(u, domain.V.Max), alongU: false, directions.AcrossV, directions.AlongV,
            basis.IsPeriodic(SurfaceParameterAxis.V));
        var target = new Bounds2d(domain.U.Min - first, domain.V.Min - second, domain.U.Max + first, domain.V.Max + second);
        var rotation = basis.DegreeU == 2 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var rotateU = rotation == SurfaceParameterAxis.U;
        var angle = ReadRotationAngle(rotateU ? basis.KnotsU : basis.KnotsV, rotateU ? domain.U : domain.V,
            rotateU ? v : u, rotateU);
        var definition = new AnalyticRevolutionExtension(cylinder.Frame, rotation, angle, null);
        var sourceExtension = OffsetBasisExtension.Create(basis, null, definition);
        var offset = new OffsetSurface3d(basis, signedOffset, sourceExtension)
            .PrepareBasisExtension(target, OffsetBasisExtensionMode.ContinueAnalytically);
        var zero = offset.BasisExtension is { } extension ? new OffsetSurface3d(basis, 0, extension) : new OffsetSurface3d(basis, 0);
        return new(offset, target, zero, prepareReversedBoundary ? offset.ExtendedBasis : null, rotation,
            rotateU ? domain.U.Min : domain.V.Min);

        double ReadRotationAngle(ReadOnlySpan<double> knots, ParameterInterval range, double height, bool aroundU)
        {
            var from = range.Min;
            var last = Radial(from);
            var total = 0.0;
            foreach (var knot in knots)
            {
                var end = Math.Min(knot, range.Max);
                if (end <= from)
                    continue;
                var next = Radial(end);
                total += Math.Atan2(last.Cross(next).Length, last.Dot(next));
                last = next;
                from = end;
                if (end == range.Max)
                    break;
            }
            return Math.Min(total, Math.Tau);

            Vector3d Radial(double at)
            {
                var p = aroundU ? basis.Evaluate(at, height) : basis.Evaluate(height, at);
                var d = p.OffsetFrom(cylinder.Frame.Origin);
                return d.Subtract(cylinder.Frame.ZAxis.Scale(cylinder.Frame.ZAxis.Dot(d)));
            }
        }

        double ReadSize(double width, (Point3d Point, Vector3d U, Vector3d V) low,
            (Point3d Point, Vector3d U, Vector3d V) high, bool alongU, bool across, bool along, bool periodic)
        {
            const double physicalFloor = 1e-6;
            var size = extensionFactor * width;
            var chord = high.Point.OffsetFrom(low.Point);
            var length = chord.Length;
            if (length > physicalFloor)
            {
                if (across && reach.Across > 0)
                    size = Math.Max(size, reach.Across * width / length);
                if (along && reach.Along > 0)
                    size = Math.Max(size, reach.Along * width / length);

                // Where the end tangents turn back to meet, the two
                // extensions stop at their first common point.
                var a = alongU ? low.U : low.V;
                var b = alongU ? high.U : high.V;
                var speedA = a.Length;
                var speedB = b.Length;
                if (speedA > 0 && speedB > 0)
                {
                    a = a.Scale(-1 / speedA);
                    b = b.Scale(1 / speedB);
                    var cross = a.Cross(b);
                    var square = cross.Dot(cross);
                    if (square > 0)
                    {
                        var s = chord.Cross(b).Dot(cross) / square;
                        var t = chord.Cross(a).Dot(cross) / square;
                        if (s > 0 && t > 0)
                            size = Math.Min(size, Math.Min(s / speedA, t / speedB));
                    }
                }
            }
            return periodic ? size * .2 : size;
        }
    }
}
