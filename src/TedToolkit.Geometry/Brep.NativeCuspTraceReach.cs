// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_executive/session/trace_reach.rs for constant radius.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct NativeCuspReachDirections(bool AcrossU, bool AcrossV, bool AlongU, bool AlongV);

    internal readonly record struct NativeCuspTraceReach(double Across, double Along, NativeCuspReachDirections First,
        NativeCuspReachDirections Second);

    // WR-609 and WR-610 set the solver's across and oblique along reach before
    // the rail ends are found. The two occurrences hold the actual blend edge.
    internal bool TryReadNativeCuspTraceReach(BrepEdgeId id, double radius, double extensionFactor,
        BrepEdgeUseReference first, BrepEdgeUseReference second, CancellationToken cancellationToken,
        out NativeCuspTraceReach reach, BrepEdgeId? smoothPredecessor = null)
    {
        reach = default;
        var edge = GetEdge(id);
        if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
            !(radius > 0 && double.IsFinite(radius)) || first.Face == second.Face)
            return false;
        var f0 = GetFace(first.Face);
        var f1 = GetFace(second.Face);
        var trim0 = GetLoop(f0.Loops[first.LoopIndex]).GetTrim(first.TrimIndex);
        var trim1 = GetLoop(f1.Loops[second.LoopIndex]).GetTrim(second.TrimIndex);
        if (trim0.Edge != id || trim1.Edge != id)
            return false;

        var angle = Math.PI / 2;
        for (var i = 1; i < 8; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = edge.Interval.Evaluate(i / 8d);
            var point = edge.Curve.Evaluate(t);
            if (ReadNormal(f0.Surface, trim0.ParameterCurve, t, point, out var n0) &&
                ReadNormal(f1.Surface, trim1.ParameterCurve, t, point, out var n1))
                angle = Math.Min(angle, Math.Acos(Math.Min(1, Math.Abs(n0.Dot(n1)))));
        }
        angle = Math.Max(angle, Math.PI / 180);
        var tan = Math.Tan(angle / 2);
        var across = (2 / tan + 1) * radius;
        var setback = radius / tan;
        var along = Math.Max(ReadObliqueEnd(a), ReadObliqueEnd(b));
        if (along > 0)
            along = 2 * along + radius;
        var short0 = ReadDirections(f0.Surface, trim0.ParameterCurve, across, extensionFactor, out var dirs0);
        var short1 = ReadDirections(f1.Surface, trim1.ParameterCurve, across, extensionFactor, out var dirs1);
        reach = new(short0 || short1 ? across : 0, along, dirs0, dirs1);
        return true;

        double ReadObliqueEnd(BrepVertexId vertex)
        {
            const double minimumSlopeSine = 1e-3;
            const double effectiveZeroRadians = 1e-4 * Math.PI / 180;
            var maximum = 0.0;
            if (!TryReadTangent(edge, vertex, out var leaving))
                return maximum;
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var candidate = new BrepEdgeId(i);
                var side = _edges[i];
                if (candidate == id || side.StartVertex == side.EndVertex || !TryReadTangent(side, vertex, out var direction))
                    continue;
                var sharesFace = false;
                foreach (var use in GetRadialEdgeUses(candidate))
                    sharesFace |= use.Face == first.Face || use.Face == second.Face;
                if (!sharesFace)
                    continue;
                // create_smooth_edge_sequence installs the same joined spline on
                // both selected guides before WR-609. The native end-tangent
                // query reads the same side of their shared join knot.
                if (candidate == smoothPredecessor)
                    direction = leaving.Scale(-1);
                var cosine = direction.Dot(leaving.Scale(-1));
                var sine = direction.Cross(leaving).Length;
                if (cosine > 0 && sine > effectiveZeroRadians)
                {
                    var projection = setback * (cosine / Math.Max(sine, minimumSlopeSine));
                    if (double.IsFinite(projection))
                        maximum = Math.Max(maximum, projection);
                }
            }
            return maximum;
        }

        static bool TryReadTangent(BrepEdge edge, BrepVertexId vertex, out Vector3d tangent)
        {
            tangent = default;
            if (edge.StartVertex == vertex)
                return edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out tangent);
            return edge.EndVertex == vertex &&
                edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).FirstDerivative.Scale(-1).TryNormalizeDirection(out tangent);
        }

        static bool ReadNormal(BSplineSurface surface, ICurve3d trim, double t, Point3d point, out Vector3d normal)
        {
            normal = default;
            var uv = trim.Evaluate(t);
            if (!surface.TryDropPointFromSeed(point, new(uv.X, uv.Y), out var foot))
                return false;
            var jet = surface.EvaluateJet(foot.Parameters.X, foot.Parameters.Y);
            return jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out normal);
        }

        static bool ReadDirections(BSplineSurface surface, ICurve3d trim, double reach, double factor,
            out NativeCuspReachDirections directions)
        {
            const double rootEffectiveZero = 1e-6;
            var bounds = surface.ActiveSurfaceBounds;
            var u = bounds.U.Midpoint;
            var v = bounds.V.Midpoint;
            var width = surface.Evaluate(bounds.U.Min, v).OffsetFrom(surface.Evaluate(bounds.U.Max, v)).Length;
            var height = surface.Evaluate(u, bounds.V.Min).OffsetFrom(surface.Evaluate(u, bounds.V.Max)).Length;
            var tangent = trim.EvaluateJet(.5 * (trim.DomainStart + trim.DomainEnd), SplineKnotSide.Right).FirstDerivative;
            var x = tangent.X * (bounds.Width > 0 ? width / bounds.Width : 0);
            var y = tangent.Y * (bounds.Height > 0 ? height / bounds.Height : 0);
            var length = Math.Sqrt(x * x + y * y);
            directions = new(true, true, true, true);
            if (length > 0)
            {
                var c = Math.Abs(x) / length;
                var s = Math.Abs(y) / length;
                directions = new(c < .9, s < .9, c > .1, s > .1);
            }
            return width > rootEffectiveZero && factor * width < reach ||
                height > rootEffectiveZero && factor * height < reach;
        }
    }
}
