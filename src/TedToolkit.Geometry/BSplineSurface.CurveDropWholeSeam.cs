// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two whole-curve seam starts and span checks in intersect/surface_drop_lib/p{1,3}.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private List<SurfaceCurveDrop>? TryTraceWholeSeam(ParameterInterval range, BSplineCurve spline)
        {
            try
            {
                return TraceWholeSeam(range, spline);
            }
            catch (ArithmeticException)
            {
                return null;
            }
        }

        private List<SurfaceCurveDrop>? TraceWholeSeam(ParameterInterval range, BSplineCurve spline)
        {
            if (bounds != surface.ActiveSurfaceBounds)
                return null;

            var closedU = IsClosed(alongU: true);
            var closedV = IsClosed(alongU: false);
            if (closedU == closedV)
                return null;

            var (uLength, vLength) = surface.EstimateDerivativeLengths();
            var uvTolerance = new Vector2d(tolerance / (1 + uLength), tolerance / (1 + vLength));
            var seam = closedU ? bounds.U : bounds.V;
            var seamTolerance = closedU ? uvTolerance.X : uvTolerance.Y;
            var source = curve.EvaluateJet(range.Min, SplineKnotSide.Right);
            Point2d? start = null;
            foreach (var seed in ReadClosestStartParameters(source.Position))
            {
                var across = closedU ? seed.X : seed.Y;
                if (Math.Abs(across - seam.Min) <= seamTolerance || Math.Abs(across - seam.Max) <= seamTolerance)
                {
                    start = seed;
                    break;
                }
            }
            if (start is not { } seedPoint)
                return null;

            var lower = OnSeam(seedPoint, seam.Min);
            var upper = OnSeam(seedPoint, seam.Max);
            if (!MovesAlongSeam(lower) || !MovesAlongSeam(upper))
                return null;

            // SmSurface::DropCurve tries the two seam starts separately. The spline partitions here are
            // the source knots. The boundary-intersection table belongs to the clipped trace.
            var sourceCuts = new List<double> { range.Min };
            foreach (var knot in spline.Knots)
                if (knot > sourceCuts[^1] && knot < range.Max)
                    sourceCuts.Add(knot);
            sourceCuts.Add(range.Max);
            var partition = new BoundaryPartition([], [], null, false);

            // The untrimmed mode has no inferred contacts or poles from the clipped partition.
            // Run on a fresh tracer so those observations do not alter either seam foot.
            var tracer = new CurveDropTrace(surface, curve, tolerance, bounds, trim: false, cancellationToken);
            var lowerTrace = FindSide(lower, seam.Min);
            var upperTrace = FindSide(upper, seam.Max);
            return lowerTrace is { } first && upperTrace is { } second ? [first, second] : null;

            Point2d OnSeam(Point2d uv, double side) => closedU ? new(side, uv.Y) : new(uv.X, side);

            bool MovesAlongSeam(Point2d uv)
            {
                var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y,
                    InDomainSide(uv.X, bounds.U), InDomainSide(uv.Y, bounds.V));
                var boundaryTangent = closedU ? dv : du;
                if (!du.Cross(dv).TryNormalizeDirection(out var normal) ||
                    !boundaryTangent.TryNormalizeDirection(out var along) ||
                    !source.FirstDerivative.TryNormalizeDirection(out var tangent))
                    return false;
                var angle = Math.Abs(Math.Atan2(normal.Dot(along.Cross(tangent)), along.Dot(tangent)));
                return Math.Min(angle, Math.PI - angle) <= Math.PI / 36;
            }

            SurfaceCurveDrop? FindSide(Point2d startUv, double side)
            {
                if (surface.TryDropIsoCurve(curve, startUv, tolerance, out var iso, range, bounds) &&
                    KeepsSide(iso.Trace, side, seamTolerance))
                    return iso;

                foreach (var candidate in tracer.Trace(sourceCuts, partition, startUv, uvTolerance))
                    if (KeepsSide(candidate.Trace, side, seam.Length / 2))
                        return candidate;
                return null;
            }

            bool KeepsSide(CurveOnSurface trace, double side, double controlAllowance)
            {
                if (trace.DomainStart != range.Min || trace.DomainEnd != range.Max)
                    return false;
                var start = trace.EvaluateUv(range.Min, SplineKnotSide.Right);
                var end = trace.EvaluateUv(range.Max, SplineKnotSide.Left);
                if (Math.Abs((closedU ? start.X : start.Y) - side) > seamTolerance ||
                    Math.Abs((closedU ? end.X : end.Y) - side) > seamTolerance)
                    return false;

                foreach (var control in trace.ParameterCurve.ControlPoints)
                    if (Math.Abs((closedU ? control.X : control.Y) - side) >= controlAllowance)
                        return false;
                return true;
            }
        }

        private void FixSeamBoundaryTangents(ref Sample start, ref Sample end, Vector2d uvTolerance)
        {
            var uStep = Math.Abs(start.Uv.X - end.Uv.X);
            var vStep = Math.Abs(start.Uv.Y - end.Uv.Y);
            if (vStep > uStep && (Follows(start.Uv.X, start.Rate.X, start.Rate.Y, bounds.U.Min, uvTolerance.X) &&
                    Follows(end.Uv.X, end.Rate.X, end.Rate.Y, bounds.U.Min, uvTolerance.X) ||
                Follows(start.Uv.X, start.Rate.X, start.Rate.Y, bounds.U.Max, uvTolerance.X) &&
                    Follows(end.Uv.X, end.Rate.X, end.Rate.Y, bounds.U.Max, uvTolerance.X)))
            {
                start = start with { Rate = new(0, start.Rate.Y) };
                end = end with { Rate = new(0, end.Rate.Y) };
            }
            if (uStep > vStep && (Follows(start.Uv.Y, start.Rate.Y, start.Rate.X, bounds.V.Min, uvTolerance.Y) &&
                    Follows(end.Uv.Y, end.Rate.Y, end.Rate.X, bounds.V.Min, uvTolerance.Y) ||
                Follows(start.Uv.Y, start.Rate.Y, start.Rate.X, bounds.V.Max, uvTolerance.Y) &&
                    Follows(end.Uv.Y, end.Rate.Y, end.Rate.X, bounds.V.Max, uvTolerance.Y)))
            {
                start = start with { Rate = new(start.Rate.X, 0) };
                end = end with { Rate = new(end.Rate.X, 0) };
            }

            static bool Follows(double uv, double across, double along, double limit, double uvTolerance) =>
                uv == limit || Math.Abs(uv - limit) <= uvTolerance && Math.Abs(across) <= Math.Abs(along);
        }

        private bool ReadSeamNormal(double t, Point2d uv, SplineKnotSide side, out double distance, out double deviation)
        {
            var clamped = Clamp(uv);
            var source = curve.EvaluateJet(t, side);
            // TestSpanAccuracy evaluates the original span and rejects an out-of-range sample
            // whose model-space movement to the clamped chart exceeds the fit tolerance.
            var (point, du, dv) = surface.EvaluateWithDerivatives(clamped.X, clamped.Y,
                SplineKnotSide.Right, SplineKnotSide.Right);
            const double effectiveZero = 1e-12;
            if ((Math.Abs(uv.X - clamped.X) > effectiveZero || Math.Abs(uv.Y - clamped.Y) > effectiveZero) &&
                surface.EvaluateForTrim(uv).Point.OffsetFrom(point).Length > tolerance)
            {
                distance = deviation = 0;
                return false;
            }

            var sideU = du.Dot(source.FirstDerivative) >= 0 ? SplineKnotSide.Right : SplineKnotSide.Left;
            var sideV = dv.Dot(source.FirstDerivative) >= 0 ? SplineKnotSide.Right : SplineKnotSide.Left;
            if (sideU == SplineKnotSide.Left || sideV == SplineKnotSide.Left)
                (point, du, dv) = surface.EvaluateWithDerivatives(clamped.X, clamped.Y, sideU, sideV);
            if (!du.Cross(dv).TryNormalizeDirection(out var normal))
            {
                distance = deviation = 0;
                return false;
            }

            var offset = source.Position.OffsetFrom(point);
            distance = Math.Abs(offset.Dot(normal));
            deviation = offset.Cross(normal).Length;
            return deviation < tolerance * Math.Max(distance, 1);
        }
    }
}
