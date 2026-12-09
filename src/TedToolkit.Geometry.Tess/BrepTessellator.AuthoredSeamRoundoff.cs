// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the two fixed chart sides of the spline coil in solidcore-tess/src/mesher/tests.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool TryReadAuthoredSeamEnd(BrepFaceId face, BrepTrim trim, PeriodicFaceChart periodic,
            out bool alongU, out double end)
        {
            alongU = periodic.UPeriod > 0;
            end = 0;
            if (alongU == (periodic.VPeriod > 0) || trim.Edge is not { } edge)
                return false;
            var occurrences = body.GetRadialEdgeUses(edge);
            if (occurrences.Length != 2 || occurrences[0].Face != face || occurrences[1].Face != face ||
                occurrences[0].LoopIndex != occurrences[1].LoopIndex || occurrences[0].IsUpper == occurrences[1].IsUpper)
                return false;

            var source = body.GetFace(face);
            var index = occurrences[0].IsUpper == trim.IsReversed ? 1 : 0;
            var mate = body.GetLoopTrim(new(face, false), source.Loops[occurrences[index].LoopIndex], occurrences[index].TrimIndex);
            var bounds = source.Surface.ActiveSurfaceBounds;
            var axis = alongU ? bounds.U : bounds.V;
            var other = alongU ? bounds.V : bounds.U;
            var endTolerance = SurfaceChartPoles.BoundedEndpointRoundoff(axis, 2);
            var otherTolerance = SurfaceChartPoles.BoundedEndpointRoundoff(other, 2);
            var interval = body.GetEdge(edge).Interval;
            if (!ReadLine(trim, out var a, out var b) || !ReadLine(mate, out var c, out var d))
                return false;

            var first = alongU ? a.X : a.Y;
            var last = alongU ? b.X : b.Y;
            var oppositeFirst = alongU ? c.X : c.Y;
            var oppositeLast = alongU ? d.X : d.Y;
            var aOther = alongU ? a.Y : a.X;
            var bOther = alongU ? b.Y : b.X;
            var cOther = alongU ? c.Y : c.X;
            var dOther = alongU ? d.Y : d.X;
            if (!(Math.Abs(aOther - bOther) > otherTolerance &&
                  Math.Abs(aOther - cOther) <= otherTolerance && Math.Abs(bOther - dOther) <= otherTolerance))
                return false;

            if (OnEnd(first, last, axis.Min) && OnEnd(oppositeFirst, oppositeLast, axis.Max))
                end = axis.Min;
            else if (OnEnd(first, last, axis.Max) && OnEnd(oppositeFirst, oppositeLast, axis.Min))
                end = axis.Max;
            else
                return false;
            return true;

            bool OnEnd(double firstParameter, double lastParameter, double boundary) =>
                Math.Abs(firstParameter - boundary) <= endTolerance && Math.Abs(lastParameter - boundary) <= endTolerance;

            bool ReadLine(BrepTrim item, out Point3d start, out Point3d finish)
            {
                start = finish = default;
                var curve = item.ParameterCurve;
                if (!interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
                    return false;
                try
                {
                    if (BrepCurveGeometry.ReadExactAffineSpline(curve, interval) is not
                        { Degree: 1, ControlPoints.Length: 2 } line ||
                        !line.Weights.IsEmpty && line.Weights[0] != line.Weights[1])
                        return false;
                    start = line.ControlPoints[0];
                    finish = line.ControlPoints[1];
                    return true;
                }
                catch (Exception error) when (IsGeometryRefusal(error))
                {
                    return false;
                }
            }
        }
    }
}