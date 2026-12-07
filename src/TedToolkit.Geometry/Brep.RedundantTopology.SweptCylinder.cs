// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the periodic chart placement of SolidCore's sweep/screw.rs::cylinder_piece.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryRechartCylinderPair(BrepEdgeId edge, BrepFaceId first, BrepFaceId second, CancellationToken cancellationToken)
    {
        if (!IsAffineBooleanEdge(GetEdge(edge).Curve))
            return null;
        var faces = _faces.ToArray();
        var loops = _loops.ToList();
        try
        {
            var changed = false;
            foreach (var id in new[] { first, second })
            {
                if (ReadCylinderChart(faces[id.Index].NurbsForm).HasValue)
                    continue;
                cancellationToken.ThrowIfCancellationRequested();
                if (TryRechartSweptCylinder(faces[id.Index], loops, cancellationToken) is not { } face)
                    return null;
                faces[id.Index] = face;
                changed = true;
            }
            if (!changed)
                return null;
            return new(_vertices, _edges, loops.ToArray(), faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private BrepFace? TryRechartSweptCylinder(BrepFace face, List<BrepLoop> loops, CancellationToken cancellationToken)
    {
        if (face.SurfaceLabel is not CylinderFaceLabel cylinder || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        var source = face.NurbsForm;
        var swapped = source.DegreeU == 1 && source.ControlPointCountU == 2;
        var surface = swapped ? source.SwapUV() : source;
        if (surface.DegreeU != 2 || surface.DegreeV != 1 || surface.ControlPointCountV != 2 || surface.Weights.IsEmpty ||
            !surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return null;

        var control = surface.ControlPoints;
        var axis = cylinder.Frame.ZAxis;
        if (control[1].OffsetFrom(control[0]).Dot(axis) < 0)
            axis = axis.Scale(-1);
        var origin = cylinder.Frame.Origin;
        var domain = surface.ActiveSurfaceBounds;
        var resolution = Math.Min(Tolerance / 16, 128 * (double.BitIncrement(1d) - 1) * Math.Max(1, surface.GetControlNetBounds().MaximumMagnitude));
        var ringControls = new Point3d[surface.ControlPointCountU];
        var ringWeights = new double[ringControls.Length];
        var minHeight = double.PositiveInfinity;
        var maxHeight = double.NegativeInfinity;
        for (var i = 0; i < ringControls.Length; i++)
        {
            var p = control[2 * i];
            var q = control[2 * i + 1];
            var ruling = q.OffsetFrom(p);
            var height = ruling.Dot(axis);
            if (surface.Weights[2 * i] != surface.Weights[2 * i + 1] || !(height > resolution) ||
                ruling.Subtract(axis.Scale(height)).Length > resolution)
                return null;
            var at = p.OffsetFrom(origin).Dot(axis);
            minHeight = Math.Min(minHeight, at);
            maxHeight = Math.Max(maxHeight, q.OffsetFrom(origin).Dot(axis));
            ringControls[i] = p.Along(axis, -at);
            ringWeights[i] = surface.Weights[2 * i];
        }
        if (Math.Abs(control[^2].OffsetFrom(control[0]).Dot(axis)) <= resolution)
            return null;

        var half = BSplineCurve.FromControlNet(2, ringControls, surface.KnotsU, ringWeights);
        if (!TryMeasureAngularTraversal(half, cylinder.Frame, out var sweep) || Math.Abs(Math.Abs(sweep) - Math.PI) > 1e-12)
            return null;
        var width = domain.U.Length;
        var reflected = Array.ConvertAll(ringControls, p => origin.Along(p.OffsetFrom(origin), -1));
        if (ringControls[^1].OffsetFrom(reflected[0]).Length > resolution || reflected[^1].OffsetFrom(ringControls[0]).Length > resolution)
            return null;
        // The reflected half shares the same endpoints. Anchor them before restarting the periodic spline.
        ringControls[^1] = reflected[0];
        reflected[^1] = ringControls[0];
        half = BSplineCurve.FromControlNet(2, ringControls, surface.KnotsU, ringWeights);
        var opposite = BSplineCurve.FromControlNet(2, reflected, surface.KnotsU, ringWeights);
        if (BSplineCurve.Join([new(half), new(opposite)]) is not { } ring)
            return null;
        var seam = domain.U.Max + width / 2;
        foreach (var knot in ring.Knots)
            if (Math.Abs(knot - seam) <= 1e-13 * width)
            {
                seam = knot;
                break;
            }
        ring = ring.MoveSeam(seam).Reparameterize(new(0, 2 * width));

        // The half turn lies inside the full chart, one quarter turn from its natural seam.
        var padding = .25 * (maxHeight - minHeight) + .001;
        var axial = new ParameterInterval(minHeight - padding, maxHeight + padding);
        var net = new Point3d[2 * ring.ControlPoints.Length];
        var weights = new double[net.Length];
        for (var i = 0; i < ring.ControlPoints.Length; i++)
        {
            net[2 * i] = ring.ControlPoints[i].Along(axis, axial.Min);
            net[2 * i + 1] = ring.ControlPoints[i].Along(axis, axial.Max);
            weights[2 * i] = weights[2 * i + 1] = ring.Weights[i];
        }
        var chart = new BSplineSurface(2, 1, net, ring.Knots, [axial.Min, axial.Min, axial.Max, axial.Max], weights);
        var lower = surface.CreateIsoCurveAtV(domain.V.Min);
        var upper = surface.CreateIsoCurveAtV(domain.V.Max);
        var cells = new List<CylinderHeightCell>();
        var previous = domain.U.Min;
        foreach (var knot in surface.KnotsU)
        {
            if (!(knot > previous && knot <= domain.U.Max))
                continue;
            var range = new ParameterInterval(previous, knot);
            var a = lower.Extract(range);
            var b = upper.Extract(range);
            if (!a.Weights.SequenceEqual(b.Weights) || a.ControlPoints.Length != 3 || b.ControlPoints.Length != 3)
                return null;
            cells.Add(new(range, ReadHeights(a), ReadHeights(b), a.Weights.ToArray()));
            previous = knot;
        }
        var ids = new BrepLoopId[face.Loops.Length];
        for (var i = 0; i < ids.Length; i++)
        {
            var old = GetLoop(face.Loops[i]);
            ids[i] = new(loops.Count);
            var trims = new BrepTrim[old.TrimCount];
            for (var j = 0; j < trims.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = old.GetTrim(j);
                var curve = trim.ParameterCurve;
                var uv = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), 0);
                if (MapSweptCylinderTrim(uv, domain, cells, swapped) is not { } mapped)
                    return null;
                if (trim.Edge is { } edge && GetEdge(edge).Interval is { Length: > 0 } interval &&
                    (mapped.DomainStart != interval.Min || mapped.DomainEnd != interval.Max))
                    mapped = mapped.Reparameterize(interval);
                trims[j] = trim with { ParameterCurve = mapped };
            }
            loops.Add(new(trims, old.Vertex));
        }
        return new(swapped ? chart.SwapUV() : chart, ids, face.FirstSideIsReversed, face.MassAttribute, surfaceLabel: cylinder);

        double[] ReadHeights(BSplineCurve curve) => Array.ConvertAll(curve.ControlPoints.ToArray(), p => p.OffsetFrom(origin).Dot(axis));
    }

    private readonly record struct CylinderHeightCell(ParameterInterval Domain, double[] Lower, double[] Upper, double[] Weights);

    private static BSplineCurve? MapSweptCylinderTrim(BSplineCurve trim, Bounds2d domain, List<CylinderHeightCell> cells, bool swapped)
    {
        var offset = domain.U.Length / 2 - domain.U.Min;
        var angular = swapped ? new Vector3d(0, 1, 0) : new Vector3d(1, 0, 0);
        double U(Point3d point) => swapped ? point.Y : point.X;
        double V(Point3d point) => swapped ? point.X : point.Y;
        Point3d Map(double u, double v) => swapped ? new(v, u + offset, 0) : new(u + offset, v, 0);

        var constant = U(trim.ControlPoints[0]);
        var isMeridian = true;
        foreach (var point in trim.ControlPoints)
            isMeridian &= U(point) == constant;
        if (isMeridian)
        {
            var cell = cells.FirstOrDefault(c => c.Domain.Contains(constant));
            if (cell.Weights is null)
                return null;
            var t = (constant - cell.Domain.Min) / cell.Domain.Length;
            var b0 = (1 - t) * (1 - t) * cell.Weights[0];
            var b1 = 2 * (1 - t) * t * cell.Weights[1];
            var b2 = t * t * cell.Weights[2];
            var sum = b0 + b1 + b2;
            var lo = (b0 * cell.Lower[0] + b1 * cell.Lower[1] + b2 * cell.Lower[2]) / sum;
            var hi = (b0 * cell.Upper[0] + b1 * cell.Upper[1] + b2 * cell.Upper[2]) / sum;
            var points = Array.ConvertAll(trim.ControlPoints.ToArray(), p => Map(constant, double.Lerp(lo, hi, (V(p) - domain.V.Min) / domain.V.Length)));
            return BSplineCurve.FromControlNet(trim.Degree, points, trim.Knots, trim.Weights);
        }

        var cuts = new SortedSet<double>();
        foreach (var knot in trim.Knots)
            if (trim.DomainStart <= knot && knot <= trim.DomainEnd)
                cuts.Add(knot);
        var resolution = 32 * (double.BitIncrement(1d) - 1) * (trim.DomainEnd - trim.DomainStart);
        foreach (var cell in cells.Skip(1))
        {
            var at = swapped ? new Point3d(0, cell.Domain.Min, 0) : new(cell.Domain.Min, 0, 0);
            var cut = new Plane3d(at, angular);
            foreach (var hit in trim.IntersectPlane(cut))
            {
                AddCut(hit.Parameters.Min);
                AddCut(hit.Parameters.Max);
            }
        }
        var spans = cuts.ToArray();
        var segments = new BSplineJoinSegment[spans.Length - 1];
        for (var i = 0; i < segments.Length; i++)
        {
            var range = new ParameterInterval(spans[i], spans[i + 1]);
            var piece = trim.Extract(range);
            var angle = U(piece.Evaluate(range.Midpoint));
            var cell = cells.FirstOrDefault(c => c.Domain.Contains(angle));
            if (cell.Weights is null || ComposeCylinderTrim(piece, domain.V, cell, swapped, offset) is not { } mapped)
                return null;
            segments[i] = new(mapped);
        }
        return BSplineCurve.Join(segments);

        void AddCut(double parameter)
        {
            if (!cuts.GetViewBetween(parameter - resolution, parameter + resolution).Any())
                cuts.Add(parameter);
        }
    }

    private static BSplineCurve? ComposeCylinderTrim(BSplineCurve trim, ParameterInterval profile, CylinderHeightCell cell,
        bool swapped, double offset)
    {
        var count = trim.ControlPoints.Length;
        var weights = new Interval[count];
        var angle = new Interval[count];
        var complement = new Interval[count];
        var across = new Interval[count];
        var remaining = new Interval[count];
        var translated = new Interval[count];
        var angularResolution = 128 * (double.BitIncrement(1d) - 1) * cell.Domain.MaximumMagnitude;
        for (var i = 0; i < count; i++)
        {
            var p = trim.ControlPoints[i];
            var (u, v) = swapped ? (p.Y, p.X) : (p.X, p.Y);
            if (!cell.Domain.Contains(u, angularResolution))
                return null;
            weights[i] = trim.Weights.IsEmpty ? 1 : trim.Weights[i];
            angle[i] = ((Interval)u - cell.Domain.Min) / cell.Domain.Length * weights[i];
            complement[i] = weights[i] - angle[i];
            across[i] = ((Interval)v - profile.Min) / profile.Length * weights[i];
            remaining[i] = weights[i] - across[i];
            translated[i] = ((Interval)u + offset) * weights[i];
        }

        // Compose both homogeneous height rails with the angular trim. Then
        // interpolate between those heights with the trim's original ruling coordinate.
        var basis = RoundedBernstein.ComposeBasis(angle, complement, 2);
        var length = basis[0].Length;
        var low = new Interval[length];
        var high = new Interval[length];
        var divisor = new Interval[length];
        for (var i = 0; i < basis.Length; i++)
        for (var j = 0; j < length; j++)
        {
            var term = basis[i][j] * cell.Weights[i];
            low[j] += term * cell.Lower[i];
            high[j] += term * cell.Upper[i];
            divisor[j] += term;
        }
        var first = RoundedBernstein.Product(translated, divisor);
        var second = RoundedBernstein.Product(low, remaining);
        var lift = RoundedBernstein.Product(high, across);
        var denominator = RoundedBernstein.Product(weights, divisor);
        var points = new Point3d[denominator.Length];
        var resultWeights = new double[denominator.Length];
        for (var i = 0; i < points.Length; i++)
        {
            if (!(denominator[i].Low > 0))
                return null;
            var u = Center(first[i] / denominator[i]);
            var v = Center((second[i] + lift[i]) / denominator[i]);
            points[i] = swapped ? new(v, u, 0) : new(u, v, 0);
            resultWeights[i] = Center(denominator[i]);
            if (!points[i].IsFinite || !(resultWeights[i] > 0 && double.IsFinite(resultWeights[i])))
                return null;
        }
        return BSplineCurve.FromControlNet(points.Length - 1, points, BernsteinPolynomial.UnitKnots(points.Length), resultWeights)
            .Reparameterize(new(trim.DomainStart, trim.DomainEnd));

        static double Center(Interval value) => double.Lerp(value.Low, value.High, .5);
    }
}
