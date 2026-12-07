// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts band_seam and seat_on_ruling in solidcore-step/src/assembly/seams.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static bool TryCloseSeatedCylinderBand(ulong id, CylinderSurface3d cylinder, ParameterLoopUse[] lower,
        ParameterLoopUse[] upper, int lowerVertex, int upperVertex, double tolerance, StepFaceTopology topology,
        List<LoopRecord> loops, [NotNullWhen(true)] out SurfaceSplineForm? form, out int loop)
    {
        form = null;
        loop = default;
        var a = cylinder.Frame.ToLocal(Read(topology.Vertex(lowerVertex).Point));
        var b = cylinder.Frame.ToLocal(Read(topology.Vertex(upperVertex).Point));
        if (!(a.Z < b.Z) || lowerVertex == upperVertex || lower.Length is < 1 or > 4 || upper.Length is < 1 or > 4)
            return false;

        var retainUpper = OffQuarter(b) < OffQuarter(a);
        var anchor = retainUpper ? b : a;
        var frame = cylinder.Frame;
        var radial = frame.XAxis.Scale(anchor.X).Add(frame.YAxis.Scale(anchor.Y));
        if (!radial.TryNormalizeDirection(out var x) || !Frame3d.TryCreate(frame.Origin, x, frame.ZAxis.Cross(x), out var seated))
            return false;
        var movedVertex = retainUpper ? lowerVertex : upperVertex;
        var keptVertex = retainUpper ? upperVertex : lowerVertex;
        var original = Read(topology.Vertex(movedVertex).Point);
        var proposed = seated.Origin.Along(seated.ZAxis, retainUpper ? a.Z : b.Z).Along(seated.XAxis, cylinder.Radius);
        var gap = proposed.OffsetFrom(original).Length;
        if (!(gap > 1e-10 && gap <= tolerance))
            return false;

        SurfaceSplineForm candidate;
        LoopRecord lowerRim;
        LoopRecord upperRim;
        VertexRecord replacement;
        VertexRecord retained;
        try
        {
            var label = new CylinderFaceLabel(seated, cylinder.Radius);
            candidate = SurfaceSplineForm.Create(label, new(0, a.Z, Math.Tau, b.Z), tolerance);
            var domain = candidate.ModeledDomain;
            var moved = retainUpper ? lower : upper;
            var kept = retainUpper ? upper : lower;
            if (!TryReboundCylinderRim(candidate.Spline, domain, moved, retainUpper, tolerance, topology,
                    out var rebound, out var movedCircle) ||
                !BrepConverter.TryRecoverFittedParameterLoop(candidate.Spline, topology.Edges, kept, out var fixedRim, tolerance, domain))
                return false;
            lowerRim = retainUpper ? rebound : fixedRim;
            upperRim = retainUpper ? fixedRim : rebound;
            if (!MatchesBandEnds(lowerRim, domain.U.Min, domain.U.Max, domain.V.Min, SurfaceParameterAxis.U) ||
                !MatchesBandEnds(upperRim, domain.U.Max, domain.U.Min, domain.V.Max, SurfaceParameterAxis.U))
                return false;

            var ruling = candidate.Spline.CreateIsoCurveAtU(domain.U.Min, domain.V);
            var lowerPoint = ruling.Evaluate(domain.V.Min);
            var upperPoint = ruling.Evaluate(domain.V.Max, SplineKnotSide.Left);
            if (!topology.TrySeatCircularVertex(movedVertex, retainUpper ? lowerPoint : upperPoint,
                    movedCircle, tolerance, out replacement) ||
                !topology.TryReadRulingEndpointReach(keptVertex, retainUpper ? upperPoint : lowerPoint,
                    tolerance, out retained))
                return false;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        topology.SetRulingVertex(movedVertex, replacement);
        topology.SetRulingVertex(keptVertex, retained);
        var bounds = candidate.ModeledDomain;
        loop = CloseBandLoop(id, candidate.Spline, SurfaceParameterAxis.U, bounds.U, bounds.V,
            lowerRim, upperRim, lowerVertex, upperVertex, tolerance, topology, loops);
        form = candidate;
        return true;

        static double OffQuarter(Point3d local) => Math.Abs(Math.IEEERemainder(Math.Atan2(local.Y, local.X), Math.PI / 2));
    }

    private static bool TryReboundCylinderRim(BSplineSurface surface, Bounds2d domain, ParameterLoopUse[] uses,
        bool lower, double tolerance, StepFaceTopology topology, [NotNullWhen(true)] out LoopRecord? ring,
        [NotNullWhen(true)] out CircleRecord? circle)
    {
        ring = null;
        circle = null;
        var total = new CompensatedSum();
        foreach (var use in uses)
        {
            var edge = topology.Edges[use.Edge];
            if (edge is not { CurveLabel: CircleRecord label, Curve: HomogeneousSplineCurveRecord { Degree: 2 } } ||
                (circle is not null && label != circle))
                return false;
            circle = label;
            total.Add(edge.End - edge.Start);
        }
        if (circle is null || Math.Abs(total.Value - 4) > ConicSplineForm.TurnSlack)
            return false;

        var trims = new TrimRecord[uses.Length];
        var covered = new CompensatedSum();
        var u = lower ? domain.U.Min : domain.U.Max;
        var height = lower ? domain.V.Min : domain.V.Max;
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            var modeled = topology.Modeled[use.Edge];
            var range = modeled.Interval;
            covered.Add(range.Length);
            var fraction = i == uses.Length - 1 ? 1 : covered.Value / total.Value;
            var next = domain.U.Evaluate(lower ? fraction : 1 - fraction);
            if (!(lower ? next > u : next < u) || !domain.U.Contains(next))
                return false;
            var (from, to) = use.IsReversed ? (next, u) : (u, next);
            var line = new BSplineCurve2d(1, [new(from, height), new(to, height)], [range.Min, range.Min, range.Max, range.Max]);
            // The source edge is fixed. Prove this new trim on its original interval, including
            // the displacement at the seam and the parameter variation along the entire rim arc.
            if (!modeled.Curve.TryBoundLiftGap(line.EmbeddedCurve, surface, out var lift, range, tolerance / 8, tolerance) ||
                !(lift <= tolerance))
                return false;
            trims[i] = new(use.Edge, null, use.IsReversed, UvCurveConverter.ToRecord(line));
            u = next;
        }
        ring = new([.. trims]);
        return true;
    }

    private sealed partial class StepFaceTopology
    {
        internal bool TrySeatCircularVertex(int index, Point3d point, CircleRecord circle, double tolerance, out VertexRecord vertex)
        {
            var original = _vertices[index];
            vertex = original;
            var gap = EndpointGap(Read(original.Point), point);
            if (!(gap > 1e-10 && gap <= tolerance))
                return false;
            var widest = gap;
            for (var i = 0; i < Edges.Count; i++)
            {
                var edge = Edges[i];
                if (edge.StartVertex != index && edge.EndVertex != index)
                    continue;
                if (edge.CurveLabel != circle)
                    return false;
                var curve = Modeled[i].Curve;
                if (edge.StartVertex == index)
                    widest = Math.Max(widest, EndpointGap(curve.Evaluate(edge.Start), point));
                if (edge.EndVertex == index)
                    widest = Math.Max(widest, EndpointGap(curve.Evaluate(edge.End, SplineKnotSide.Left), point));
            }
            if (!(widest <= Math.Max(tolerance, original.Tolerance)))
                return false;
            vertex = original with { Point = Write(point), Tolerance = Math.Max(original.Tolerance, double.BitIncrement(1.5 * widest)) };
            return double.IsFinite(vertex.Tolerance);
        }

        internal bool TryReadRulingEndpointReach(int index, Point3d point, double tolerance, out VertexRecord vertex)
        {
            vertex = _vertices[index];
            var gap = EndpointGap(Read(vertex.Point), point);
            if (!(gap <= tolerance))
                return false;
            vertex = vertex with { Tolerance = Math.Max(vertex.Tolerance, gap) };
            return true;
        }

        internal void SetRulingVertex(int index, VertexRecord vertex) => _vertices[index] = vertex;

        private static double EndpointGap(Point3d endpoint, Point3d vertex) =>
            (new RoundedVector3d(endpoint) - new RoundedVector3d(vertex)).ScaledLength().High;
    }
}
