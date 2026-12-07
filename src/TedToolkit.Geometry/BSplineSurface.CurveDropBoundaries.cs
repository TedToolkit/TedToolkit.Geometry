// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the coincident boundary intervals of SmSurfaceDropCurve::FindBoundaryStartPoints in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private readonly record struct BoundaryContact(double Source, double Edge);
        private readonly record struct BoundaryCorrespondence(SurfaceBoundarySides Side, ParameterInterval Source,
            double EdgeStart, double EdgeEnd, BoundaryParameterMap Map);
        private readonly record struct BoundaryRootChart(ParameterInterval Source, ParameterInterval Edge,
            double[][] Equation, int Direction);
        private readonly record struct BoundaryNormalRoot(int EquationDirection, int AlongDirection,
            bool UsesTransverse = false, double[][]? CombinedEquation = null, BoundaryRootChart[]? Charts = null);
        private readonly record struct BoundaryParameterMap(double Factor, BSplineCurve? Rational = null,
            ImplicitBoundaryProjection? Implicit = null)
        {
            public bool IsStationaryMaximum => Implicit is { Root.AlongDirection: < 0 };

            public (double Value, double? Rate) Evaluate(double fraction, Point3d target)
            {
                if (Implicit is { } map)
                    return (fraction is 0 or 1 ? fraction : map.SolveEdgeFraction(fraction, target), null);

                if (Rational is { } rational)
                {
                    var (point, derivative) = rational.EvaluateWithDerivative(fraction);
                    return (point.X, derivative.X);
                }

                var weight0 = Factor <= 1 ? 1 : 1 / Factor;
                var weight1 = Factor <= 1 ? Factor : 1;
                var denominator = double.Lerp(weight0, weight1, fraction);
                return (fraction * weight1 / denominator, (weight0 / denominator) * (weight1 / denominator));
            }
        }

        private readonly record struct ImplicitBoundaryProjection(BSplineCurve Edge, BSplineCurve? Inward, BoundaryNormalRoot Root)
        {
            public double SolveEdgeFraction(double fraction, Point3d target)
            {
                if (Root.CombinedEquation is { } equation)
                    return SolveCoefficientEquation(equation, fraction, Root.EquationDirection);
                if (Root.Charts is { } charts)
                {
                    foreach (var chart in charts)
                    {
                        if (fraction > chart.Source.Max)
                            continue;
                        var local = Math.Clamp((fraction - chart.Source.Min) / chart.Source.Length, 0, 1);
                        var coordinate = SolveCoefficientEquation(chart.Equation, local, chart.Direction);
                        return chart.Edge.Evaluate(coordinate);
                    }
                    return charts[^1].Edge.Max;
                }
                var lower = 0d;
                var upper = 1d;
                // Verification already established a single bracketed normal root.
                for (var i = 0; i < 54; i++)
                {
                    var middle = double.Lerp(lower, upper, .5);
                    Point3d point;
                    Vector3d tangent;
                    if (Inward is { } inward)
                    {
                        point = Edge.Evaluate(middle);
                        tangent = inward.Evaluate(middle).OffsetFrom(point);
                    }
                    else
                        (point, tangent) = Edge.EvaluateWithDerivative(middle);
                    var offset = target.OffsetFrom(point);
                    if (!offset.TryNormalizeDirection(out var direction) || !tangent.TryNormalizeDirection(out var unitTangent))
                        return middle;
                    var residual = direction.Dot(unitTangent);
                    if (residual == 0)
                        return middle;
                    if (Root.EquationDirection * residual > 0)
                        lower = middle;
                    else
                        upper = middle;
                }
                return double.Lerp(lower, upper, .5);
            }

            private static double SolveCoefficientEquation(double[][] equation, double fraction, int direction)
            {
                var size = Math.Max(equation.Length, equation[0].Length);
                Span<double> work = size <= 64 ? stackalloc double[size] : new double[size];
                Span<double> edge = equation.Length <= 64 ? stackalloc double[equation.Length] : new double[equation.Length];
                for (var i = 0; i < edge.Length; i++)
                    edge[i] = BSplineCurve.EvaluateBernstein(equation[i], fraction, work);

                var lower = 0d;
                var upper = 1d;
                for (var pass = 0; pass < 54; pass++)
                {
                    var middle = double.Lerp(lower, upper, .5);
                    var value = BSplineCurve.EvaluateBernstein(edge, middle, work);
                    if (value == 0 || middle == lower || middle == upper)
                        return middle;
                    if (direction * value > 0)
                        lower = middle;
                    else
                        upper = middle;
                }
                return double.Lerp(lower, upper, .5);
            }
        }
        private readonly List<BoundaryCorrespondence> _boundaryCorrespondences = [];

        private List<BoundaryContact> FindRegularBoundaryContacts(SurfaceBoundarySides side, ParameterInterval range,
            BSplineCurve? spatial, BSplineSurface? patch, out bool complete)
        {
            var along = IsConstantPoleU(side) ? bounds.V : bounds.U;
            var trace = new CurveOnSurface(surface, new BSplineCurve(1,
                [ToPoint(BoundaryCoordinates(side, along.Min)), ToPoint(BoundaryCoordinates(side, along.Max))],
                [along.Min, along.Min, along.Max, along.Max]), bounds);
            var contacts = new List<BoundaryContact>();
            var overlaps = new List<SplineCurveOverlap>();
            var edge = default(BSplineCurve);
            var inward = default(BSplineCurve);
            if (spatial is not null && patch is not null)
            {
                (edge, inward) = ReadBoundaryRows(patch, side);
                if (TryReadCommonBoundaryNormal(side, along, edge, inward, out var normal) &&
                    TryAddPlanarContacts(spatial, edge, range, along, normal, contacts))
                {
                    complete = true;
                    return contacts;
                }

                // Contact on the spatial edge also satisfies the two normal equations.
                // Keep both ends of the paired interval, even for a nonlinear correspondence.
                try
                {
                    overlaps.AddRange(spatial.FindCoincidentSpans(edge, range, along));
                }
                catch (ArithmeticException)
                {
                    // The normal search can still resolve contacts when the spatial pair is ill-conditioned.
                }
            }

            var hits = trace.SearchSurfaceCrossings(curve, range, along, tolerance, 4096, out complete, overlaps: overlaps);
            if (!complete && spatial is not null && edge is not null && inward is not null)
            {
                var originalCount = overlaps.Count;
                AddVerifiedNormalOverlaps(spatial, range, edge, inward, side, along, overlaps);
                if (overlaps.Count != originalCount)
                    hits = trace.SearchSurfaceCrossings(curve, range, along, tolerance, 4096, out complete, overlaps: overlaps);
            }
            // Range endpoints remain usable when another pair exhausts the search.
            foreach (var overlap in overlaps)
            {
                contacts.Add(new(overlap.FirstParameters.Min, overlap.SecondStartParameter));
                contacts.Add(new(overlap.FirstParameters.Max, overlap.SecondEndParameter));
            }
            foreach (var hit in hits)
                contacts.Add(new(hit.Witness.FirstParameter, hit.Witness.SecondParameter));
            if (!complete && spatial is not null && edge is not null && overlaps.Count > 0)
            {
                // An overlap endpoint can share its normal line with an isolated
                // contact on a later span, even if the two-parameter search stopped.
                var scale = Math.Max(ControlBounds(spatial).MaximumMagnitude, ControlBounds(edge).MaximumMagnitude);
                var allowance = 512 * DropRoundoff * scale;
                var endpoints = overlaps.SelectMany(overlap => new[] { overlap.SecondStartParameter, overlap.SecondEndParameter });
                foreach (var s in endpoints.Distinct())
                {
                    try
                    {
                        AddBoundaryNormalContacts(spatial, edge, range, side, s, allowance, contacts);
                    }
                    catch (ArithmeticException)
                    {
                        // Preserve contacts already verified on other normal lines.
                    }
                }
            }
            return contacts;
        }

        private static bool TryAddPlanarContacts(BSplineCurve source, BSplineCurve edge, ParameterInterval range,
            ParameterInterval along, Vector3d normal, List<BoundaryContact> contacts)
        {
            var projection = PlaneProjection3d.Parallel(edge.ControlPoints[0], normal);
            try
            {
                var result = source.IntersectProjectedCurve(edge, projection, 0, range, along);
                foreach (var hit in result.Points)
                    contacts.Add(new(hit.Witness.FirstParameter, hit.Witness.SecondParameter));
                foreach (var overlap in result.Overlaps)
                {
                    contacts.Add(new(overlap.Start.FirstParameter, overlap.Start.SecondParameter));
                    contacts.Add(new(overlap.End.FirstParameter, overlap.End.SecondParameter));
                }
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        private bool TryReadCommonBoundaryNormal(SurfaceBoundarySides side, ParameterInterval along, BSplineCurve edge,
            BSplineCurve inward, out Vector3d normal)
        {
            var mid = BoundaryCoordinates(side, along.Midpoint);
            if (!surface.TryEvaluateNormal(mid.X, mid.Y, out normal, InDomainSide(mid.X, bounds.U), InDomainSide(mid.Y, bounds.V)))
                return false;

            // Both edge partials are in this plane if the boundary row and
            // its first inward row lie in it, including for rational weights.
            var origin = edge.ControlPoints[0];
            var scale = Math.Max(ControlBounds(edge).MaximumLength, ControlBounds(inward).MaximumLength);
            var allowance = 128 * DropRoundoff * scale;
            return Coplanar(edge.ControlPoints, origin, normal, allowance) &&
                Coplanar(inward.ControlPoints, origin, normal, allowance);

            static bool Coplanar(ReadOnlySpan<Point3d> controls, Point3d origin, Vector3d normal, double allowance)
            {
                foreach (var point in controls)
                    if (!(Math.Abs(point.OffsetFrom(origin).Dot(normal)) <= allowance))
                        return false;
                return true;
            }
        }

        private static (BSplineCurve Edge, BSplineCurve Inward) ReadBoundaryRows(BSplineSurface patch, SurfaceBoundarySides side) =>
            (ReadBoundaryRow(patch, side, 0), ReadBoundaryRow(patch, side, 1));

        private static BSplineCurve ReadBoundaryRow(BSplineSurface patch, SurfaceBoundarySides side, int inwardIndex)
        {
            var fixedU = IsConstantPoleU(side);
            var upper = side is SurfaceBoundarySides.MaximumU or SurfaceBoundarySides.MaximumV;
            var count = fixedU ? patch.ControlPointCountV : patch.ControlPointCountU;
            var depth = fixedU ? patch.ControlPointCountU : patch.ControlPointCountV;
            var stride = fixedU ? count : 1;
            var along = fixedU ? 1 : depth;
            var start = (upper ? depth - 1 - inwardIndex : inwardIndex) * stride;
            var points = new Point3d[count];
            var weights = patch.Weights.IsEmpty ? [] : new double[count];
            for (var i = 0; i < count; i++)
            {
                var index = start + i * along;
                points[i] = patch.ControlPoints[index];
                if (weights.Length > 0)
                    weights[i] = patch.Weights[index];
            }
            return BSplineCurve.FromControlNet(fixedU ? patch.DegreeV : patch.DegreeU, points,
                fixedU ? patch.KnotsV : patch.KnotsU, weights);
        }

        private void AddVerifiedNormalOverlaps(BSplineCurve source, ParameterInterval range, BSplineCurve edge,
            BSplineCurve inward, SurfaceBoundarySides side, ParameterInterval along, List<SplineCurveOverlap> overlaps)
        {
            var box = surface.GetControlNetBounds();
            var sourceBox = ControlBounds(source);
            box = box.Include(sourceBox.Min).Include(sourceBox.Max);
            var origin = box.Min.Midpoint(box.Max);
            var scale = Math.Max(box.Max.OffsetFrom(origin).MaximumMagnitude, box.Min.OffsetFrom(origin).MaximumMagnitude);
            if (!(scale > 0 && double.IsFinite(scale)))
                return;
            var normalBounds = new NormalProjectionBounds(surface, scale, origin);
            var margin = 512 * DropRoundoff * Math.Max(scale, box.MaximumMagnitude);
            var edgeSpans = ReadSpans(edge.Knots.ToArray(), edge.Degree, along);
            foreach (var (a, _) in ReadSpans(source.Knots.ToArray(), source.Degree, range))
            {
                var spatial = source.Extract(a);
                var spatialBox = ControlBounds(spatial);
                foreach (var (b, _) in edgeSpans)
                {
                    if (!normalBounds.MayContainCrossing(new(BoundaryCoordinates(side, b.Min), BoundaryCoordinates(side, b.Max)), spatialBox))
                        continue;
                    var boundary = edge.Extract(b);
                    var contacts = ReadPairedBoundaryEndpoints(spatial, boundary, a, b, side, margin);
                    for (var i = 0; i < contacts.Count; i++)
                    for (var j = i + 1; j < contacts.Count; j++)
                    {
                        var first = contacts[i];
                        var last = contacts[j];
                        if (!(first.Source < last.Source) || first.Edge == last.Edge)
                            continue;
                        if (overlaps.Any(overlap => overlap.FirstParameters.Min <= first.Source && last.Source <= overlap.FirstParameters.Max &&
                            new ParameterInterval(overlap.SecondStartParameter, overlap.SecondEndParameter).Contains(first.Edge) &&
                            new ParameterInterval(overlap.SecondStartParameter, overlap.SecondEndParameter).Contains(last.Edge)))
                            continue;

                        var sourceRange = new ParameterInterval(first.Source, last.Source);
                        var edgeRange = new ParameterInterval(first.Edge, last.Edge);
                        var reversed = first.Edge > last.Edge;
                        var matchedEdge = boundary.Extract(edgeRange);
                        var matchedInward = inward.Extract(edgeRange);
                        if (reversed)
                        {
                            matchedEdge = matchedEdge.Reverse();
                            matchedInward = matchedInward.Reverse();
                        }
                        if (FindBoundaryCorrespondence(spatial.Extract(sourceRange), matchedEdge, matchedInward) is { } map)
                        {
                            overlaps.Add(new(sourceRange, first.Edge, last.Edge, 0));
                            // A stationary maximum along the edge still partitions
                            // the search. Continuation only uses the minimum branch.
                            if (!map.IsStationaryMaximum)
                                _boundaryCorrespondences.Add(new(side, sourceRange, first.Edge, last.Edge, map));
                        }
                    }
                }
            }
        }

        private static BoundaryParameterMap? FindBoundaryCorrespondence(BSplineCurve source, BSplineCurve edge, BSplineCurve inward)
        {
            if (VerifyNormalSpans(source, edge, inward))
                return new(1);

            var middle = ReadFractions(.5);
            foreach (var fraction in middle)
            {
                // A fractional-linear map sends the midpoint to factor / (1 + factor).
                // Its composition with a Bézier span scales homogeneous control i by factor^i.
                var factor = fraction / (1 - fraction);
                var mapEdge = Reweight(edge, factor);
                var mapInward = Reweight(inward, factor);
                if (mapEdge is not null && mapInward is not null && VerifyNormalSpans(source, mapEdge, mapInward))
                    return new(factor);
            }

            if (middle.Count > 0)
            {
                var first = ReadFractions(.25);
                var last = ReadFractions(.75);
                foreach (var a in first)
                foreach (var b in middle)
                foreach (var c in last)
                    if (a < b && b < c && FitRationalBoundaryMap(source, edge, inward, 2, [a, b, c]) is { } quadratic)
                        return new(1, quadratic);
            }
            if (ReadImplicitNormalRoot(source, edge, inward) is { } root)
            {
                var unit = new ParameterInterval(0, 1);
                var transverse = root.UsesTransverse ? inward.Reparameterize(unit) : null;
                return new(1, Implicit: new(edge.Reparameterize(unit), transverse, root));
            }
            // The numerator and denominator of a reduced rational root divide
            // the first and last nonzero coefficients of the along-edge equation.
            // Both of those coefficients have at most the source Bézier degree.
            var maximumDegree = Math.Min(source.Degree, (LuFactorization.MaximumOrder + 1) / 2);
            for (var degree = 3; degree <= maximumDegree; degree++)
            {
                var samples = ReadUnambiguousSamples(degree);
                if (samples is not null && FitRationalBoundaryMap(source, edge, inward, degree, samples) is { } rational)
                    return new(1, rational);
            }
            return null;

            double[]? ReadUnambiguousSamples(int degree)
            {
                var samples = new double[2 * degree - 1];
                var previous = 0d;
                for (var i = 0; i < samples.Length; i++)
                {
                    var candidates = ReadFractions((i + 1d) / (samples.Length + 1), checkTransverse: true);
                    if (candidates.Count != 1 || candidates[0] <= previous)
                        return null;
                    samples[i] = previous = candidates[0];
                }
                return samples;
            }

            List<double> ReadFractions(double fraction, bool checkTransverse = false)
            {
                var sourcePoint = source.Evaluate(double.Lerp(source.DomainStart, source.DomainEnd, fraction));
                var length = edge.DomainEnd - edge.DomainStart;
                var result = new List<double>();
                foreach (var hit in edge.SolvePoint(sourcePoint, new(CurvePointQuery.Normal)))
                {
                    var value = (hit.Parameters.Min - edge.DomainStart) / length;
                    if (!hit.IsRange && 0 < value && value < 1 &&
                        (!checkTransverse || IsTransverseNormal(sourcePoint, hit.Parameters.Min)))
                        result.Add(value);
                }
                return result;
            }

            bool IsTransverseNormal(Point3d target, double parameter)
            {
                var point = edge.Evaluate(parameter);
                var across = inward.Evaluate(parameter).OffsetFrom(point);
                var margin = 512 * DropRoundoff * Math.Max(target.MaximumMagnitude, point.MaximumMagnitude);
                return across.TryNormalizeDirection(out var unit) &&
                    Math.Abs(target.OffsetFrom(point).Dot(unit)) <= margin;
            }

            static BSplineCurve? Reweight(BSplineCurve spline, double factor)
            {
                var weights = new double[spline.Degree + 1];
                var scale = spline.Weights.IsEmpty ? 1 : spline.Weights.ToArray().Max();
                for (var i = 0; i < weights.Length; i++)
                {
                    var weight = spline.Weights.IsEmpty ? 1 : spline.Weights[i] / scale;
                    weights[i] = weight * Math.Pow(factor, factor > 1 ? i - spline.Degree : i);
                    if (!(weights[i] > 0))
                        return null;
                }
                return BSplineCurve.FromControlNet(spline.Degree, spline.ControlPoints, spline.Knots, weights);
            }
        }

        private static BSplineCurve? FitRationalBoundaryMap(BSplineCurve source, BSplineCurve edge, BSplineCurve inward,
            int degree, ReadOnlySpan<double> samples)
        {
            // Solve N(t) - q(t)D(t) = 0 at the evenly spaced sample sites.
            // In Bernstein form, N starts at zero, D starts at one, and they share the last weight.
            var size = samples.Length;
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(degree + 1).Fill(1);
            var matrix = new DenseMatrix(size, size);
            var values = new double[size];
            var basis = new double[degree + 1];
            for (var row = 0; row < size; row++)
            {
                SplineBasis.Evaluate(knots, (row + 1d) / (size + 1), basis, []);
                var value = samples[row];
                for (var i = 1; i < degree; i++)
                {
                    matrix[row, i - 1] = basis[i];
                    matrix[row, degree + i - 2] = -value * basis[i];
                }
                matrix[row, size - 1] = (1 - value) * basis[degree];
                values[row] = value * basis[0];
            }
            var solution = new double[size];
            if (matrix.Solve(values, solution) != LinearSolveStatus.Success)
                return null;
            var weights = new double[degree + 1];
            weights[0] = 1;
            solution.AsSpan(degree - 1).CopyTo(weights.AsSpan(1));
            var points = new Point3d[degree + 1];
            points[^1] = new(1, 0, 0);
            var numerator = new double[degree + 1];
            var complement = new double[degree + 1];
            var scale = weights.Max();
            for (var i = 0; i <= degree; i++)
            {
                if (!(weights[i] > 0 && double.IsFinite(weights[i])))
                    return null;
                // Positive weights and ordered Cartesian controls make q monotone.
                if (0 < i && i < degree)
                {
                    var value = solution[i - 1] / weights[i];
                    var previous = points[i - 1].X;
                    if (!(value >= previous - NormalSpanRoundoff && value <= 1 + NormalSpanRoundoff))
                        return null;
                    points[i] = new(Math.Clamp(value, previous, 1), 0, 0);
                }
                weights[i] /= scale;
                numerator[i] = points[i].X * weights[i];
                complement[i] = (1 - points[i].X) * weights[i];
            }
            if (!VerifyNormalSpans(source, edge, inward, numerator, complement))
                return null;
            return BSplineCurve.FromControlNet(degree, points, knots, weights);
        }

        private Sample ProjectOnCoincidentBoundary(double parameter, SplineKnotSide side, CurveDerivatives3d source,
            Sample projected)
        {
            foreach (var correspondence in _boundaryCorrespondences)
            {
                var range = correspondence.Source;
                if (!range.Contains(parameter) ||
                    parameter == range.Min && side == SplineKnotSide.Left ||
                    parameter == range.Max && side == SplineKnotSide.Right)
                    continue;

                var fraction = (parameter - range.Min) / range.Length;
                var (mapped, slope) = correspondence.Map.Evaluate(fraction, source.Position);
                var coordinate = double.Lerp(correspondence.EdgeStart, correspondence.EdgeEnd, mapped);
                var uv = BoundaryCoordinates(correspondence.Side, coordinate);
                // Prefer the certified representation of this branch. A
                // different accepted branch keeps its own UV representative.
                if (projected.Accepted &&
                    (Math.Abs(projected.Uv.X - uv.X) > bounds.Width * 1e-6 ||
                     Math.Abs(projected.Uv.Y - uv.Y) > bounds.Height * 1e-6))
                    continue;
                var sample = ReadProjection(parameter, source, uv);
                if (!sample.Accepted)
                    continue;
                var fixedU = IsConstantPoleU(correspondence.Side);
                var rate = fixedU ? sample.Rate.Y : sample.Rate.X;
                if (slope is { } derivative)
                    rate = (correspondence.EdgeEnd - correspondence.EdgeStart) / range.Length * derivative;
                if (!double.IsFinite(rate))
                    return sample;
                return sample with { Rate = fixedU ? new(0, rate) : new(rate, 0) };
            }
            return projected;
        }

        private List<BoundaryContact> ReadPairedBoundaryEndpoints(BSplineCurve spatial, BSplineCurve boundary,
            ParameterInterval a, ParameterInterval b, SurfaceBoundarySides side, double allowance)
        {
            var contacts = new List<BoundaryContact>();
            foreach (var t in new[] { a.Min, a.Max })
            {
                var target = spatial.Evaluate(t);
                foreach (var hit in boundary.SolvePoint(target, new(CurvePointQuery.Normal), b))
                    if (!hit.IsRange && ReadDeviation(target, BoundaryCoordinates(side, hit.Parameters.Min)) <= allowance)
                        contacts.Add(new(t, hit.Parameters.Min));
            }
            foreach (var s in new[] { b.Min, b.Max })
                AddBoundaryNormalContacts(spatial, boundary, a, side, s, allowance, contacts);
            return contacts.Distinct().OrderBy(contact => contact.Source).ThenBy(contact => contact.Edge).ToList();
        }

        private void AddBoundaryNormalContacts(BSplineCurve spatial, BSplineCurve edge, ParameterInterval range,
            SurfaceBoundarySides side, double edgeParameter, double allowance, List<BoundaryContact> contacts)
        {
            var uv = BoundaryCoordinates(side, edgeParameter);
            if (!surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, InDomainSide(uv.X, bounds.U), InDomainSide(uv.Y, bounds.V)))
                return;
            var point = edge.Evaluate(edgeParameter);
            var projection = PlaneProjection3d.Parallel(point, normal);
            foreach (var hit in spatial.SolveProjectedPoint(point, projection, new(DistanceTolerance: allowance, DistanceLimit: 0), range))
                if (!hit.IsRange)
                    contacts.Add(new(hit.Parameters.Min, edgeParameter));
        }

        private const double NormalSpanRoundoff = 128 * DropRoundoff;

        private static BoundaryNormalRoot? ReadImplicitNormalRoot(BSplineCurve source, BSplineCurve edge, BSplineCurve inward)
        {
            if (ReadNormalControls(source, edge, inward) is not { } controls)
                return null;
            var (a, b, r) = controls;
            var tangent = ScaledNumerators(EdgeTangent(b));
            var transverse = ScaledNumerators(Difference(r, b));
            if (tangent is null || transverse is null || ReadRegularNormal(tangent, transverse) is not { } normal)
                return null;

            var gap = new DropControl[b.Length];
            var alongBlend = new double[Math.Min(gap.Length, tangent.Length)];
            var along = new (double Value, double Weight)[gap.Length + tangent.Length - 1];
            var direction = ReadChordOrientation();
            return direction != 0 ? new(direction, direction) : ReadCoupledNormalRoot(a, b, tangent, transverse);

            int ReadChordOrientation()
            {
                var direct = ReadBracketOrientation();
                var zeroAcross = RowsOrthogonal(transverse, NormalSpanRoundoff);
                if (direct != 0 && zeroAcross)
                    return direct;

                // If the chord has a strictly signed component along the edge tangent,
                // chord × (tangent × transverse) eliminates one equation. For each source
                // control, its dot product with the gap must vanish identically in s.
                if (!source.ControlPoints[^1].OffsetFrom(source.ControlPoints[0]).TryNormalizeDirection(out var chord))
                    return 0;
                var projection = tangent.Select(value => value.Dot(chord)).ToArray();
                if (projection[0] < 0)
                    for (var i = 0; i < projection.Length; i++)
                        projection[i] = -projection[i];
                var lower = projection.Min();
                if (!(lower > NormalSpanRoundoff) ||
                    !zeroAcross && !RowsOrthogonal(normal.Select(chord.Cross).ToArray(), NormalSpanRoundoff * lower))
                    return 0;

                // Positive normalization removes a variable factor without changing the roots.
                return direct != 0 ? direct : ReadBracketOrientation(projection);
            }

            int ReadBracketOrientation(double[]? denominator = null)
            {
                var orientation = 0;
                var lastIndex = along.Length - 1;
                foreach (var p in a)
                {
                    FillNormalGap(p, b, gap);
                    for (var i = 0; i < along.Length; i++)
                        along[i] = DotCoefficient(gap, tangent, i, alongBlend);
                    var (first, last) = (along[0], along[lastIndex]);
                    if (orientation == 0)
                        orientation = first.Value / (denominator?[0] ?? 1) >
                            last.Value / (denominator?[^1] ?? 1) ? 1 : -1;
                    if (!(orientation * first.Value >= -NormalSpanRoundoff * first.Weight) ||
                        !(orientation * last.Value <= NormalSpanRoundoff * last.Weight))
                        return 0;
                    if (denominator is not null)
                    {
                        if (!HasStrictQuotientSlope(along, denominator, orientation))
                            return 0;
                        continue;
                    }
                    for (var i = 1; i < along.Length; i++)
                    {
                        var previous = along[i - 1];
                        var current = along[i];
                        if (!(orientation * (previous.Value - current.Value) >
                            NormalSpanRoundoff * (previous.Weight + current.Weight)))
                            return 0;
                    }
                }
                return orientation;
            }

            bool RowsOrthogonal(Vector3d[] directions, double allowance)
            {
                var blend = new double[Math.Min(gap.Length, directions.Length)];
                foreach (var p in a)
                {
                    FillNormalGap(p, b, gap);
                    if (!HasZeroDotPolynomial(gap, directions, blend, allowance))
                        return false;
                }
                return true;
            }

        }

        private static void FillNormalGap(DropControl point, DropControl[] edge, DropControl[] gap)
        {
            for (var i = 0; i < edge.Length; i++)
            {
                var edgePoint = edge[i];
                gap[i] = new(point.Numerator.Scale(edgePoint.Weight).Subtract(edgePoint.Numerator.Scale(point.Weight)),
                    point.Weight * edgePoint.Weight);
            }
        }

        private static bool HasStrictQuotientSlope((double Value, double Weight)[] row, double[] denominator, int orientation)
        {
            // Bound the derivative of F/D via Bernstein coefficients of F'D - FD'.
            // D is positive, so neither its variation nor its magnitude creates a root.
            var numerator = row.Select(value => value.Value).ToArray();
            var blend = new double[Math.Min(numerator.Length, denominator.Length)];
            var margin = NormalSpanRoundoff * row.Max(value => value.Weight) *
                denominator.Max() * (numerator.Length + denominator.Length - 2);
            for (var i = 0; i < numerator.Length + denominator.Length - 2; i++)
            {
                var slope = DerivativeProduct(numerator, denominator, i, blend) -
                    DerivativeProduct(denominator, numerator, i, blend);
                if (!(orientation * slope < -margin))
                    return false;
            }
            return true;

            static double DerivativeProduct(double[] first, double[] second, int index, Span<double> blend)
            {
                var start = SplineControlNet.FillProductWeights(first.Length - 2, second.Length - 1, index, blend, out var count);
                var value = 0d;
                for (var k = 0; k < count; k++)
                {
                    var j = start + k;
                    value = Math.FusedMultiplyAdd(blend[k], (first[j + 1] - first[j]) * second[index - j], value);
                }
                return value * (first.Length - 1);
            }
        }

        private static Vector3d[]? ReadRegularNormal(Vector3d[] tangent, Vector3d[] transverse)
        {
            // A strictly signed component of the cross product rules out a
            // singular surface normal anywhere on the matched edge.
            var normal = new Vector3d[tangent.Length + transverse.Length - 1];
            var blend = new double[Math.Min(tangent.Length, transverse.Length)];
            for (var i = 0; i < normal.Length; i++)
            {
                var start = SplineControlNet.FillProductWeights(tangent.Length - 1, transverse.Length - 1, i, blend, out var count);
                for (var j = 0; j < count; j++)
                {
                    var index = start + j;
                    normal[i] = normal[i].Add(tangent[index].Cross(transverse[i - index]).Scale(blend[j]));
                }
            }
            return normal[normal.Length / 2].TryNormalizeDirection(out var axis) &&
                normal.All(value => value.Dot(axis) > NormalSpanRoundoff) ? normal : null;
        }

        private static (DropControl[] Source, DropControl[] Edge, DropControl[] Inward)? ReadNormalControls(
            BSplineCurve source, BSplineCurve edge, BSplineCurve inward)
        {
            var origin = edge.ControlPoints[0];
            var scale = 0d;
            foreach (var spline in new[] { source, edge, inward })
                foreach (var point in spline.ControlPoints)
                    scale = Math.Max(scale, point.OffsetFrom(origin).MaximumMagnitude);
            if (!(scale > 0 && double.IsFinite(scale)))
                return null;
            var a = Controls(source, origin, scale);
            var b = Controls(edge, origin, scale);
            var r = Controls(inward, origin, scale);
            return a is null || b is null || r is null ? null : (a, b, r);

            static DropControl[]? Controls(BSplineCurve curve, Point3d origin, double scale)
            {
                var result = new DropControl[curve.ControlPoints.Length];
                var weightScale = 1d;
                if (!curve.Weights.IsEmpty)
                {
                    weightScale = 0;
                    foreach (var weight in curve.Weights)
                        weightScale = Math.Max(weightScale, weight);
                }
                for (var i = 0; i < result.Length; i++)
                {
                    var weight = curve.Weights.IsEmpty ? 1 : curve.Weights[i] / weightScale;
                    if (!(weight > 0))
                        return null;
                    result[i] = new(curve.ControlPoints[i].OffsetFrom(origin).Divide(scale).Scale(weight), weight);
                }
                return result;
            }
        }

        private static bool VerifyNormalSpans(BSplineCurve source, BSplineCurve edge, BSplineCurve inward,
            ReadOnlySpan<double> numerator = default, ReadOnlySpan<double> complement = default)
        {
            if (ReadNormalControls(source, edge, inward) is not { } controls)
                return false;
            var (a, b, r) = controls;
            if (!numerator.IsEmpty)
            {
                b = Compose(b, numerator, complement);
                r = Compose(r, numerator, complement);
            }
            // After composition all three rational spans share the source fraction.
            // Test the two homogeneous tangential polynomials by Bernstein coefficients.
            var gap = Difference(a, b);
            return IsOrthogonal(gap, EdgeTangent(b)) && IsOrthogonal(gap, Difference(r, b));

            static DropControl[] Compose(DropControl[] controls, ReadOnlySpan<double> numerator, ReadOnlySpan<double> complement)
            {
                // Homogeneous de Casteljau with polynomial multipliers D - N and N.
                // The common denominator D^degree cancels in the rational curve.
                var level = new DropControl[controls.Length][];
                for (var i = 0; i < controls.Length; i++)
                    level[i] = [controls[i]];

                Span<double> blend = stackalloc double[numerator.Length];
                for (var remaining = controls.Length - 1; remaining > 0; remaining--)
                {
                    for (var i = 0; i < remaining; i++)
                    {
                        var left = level[i];
                        var right = level[i + 1];
                        var product = new DropControl[left.Length + numerator.Length - 1];
                        for (var k = 0; k < product.Length; k++)
                        {
                            var start = SplineControlNet.FillProductWeights(left.Length - 1, numerator.Length - 1,
                                k, blend, out var count);
                            var point = default(Vector3d);
                            var weight = 0d;
                            for (var j = 0; j < count; j++)
                            {
                                var control = start + j;
                                var scalar = k - control;
                                var l = blend[j] * complement[scalar];
                                var r = blend[j] * numerator[scalar];
                                point = point.Add(left[control].Numerator.Scale(l)).Add(right[control].Numerator.Scale(r));
                                weight = Math.FusedMultiplyAdd(l, left[control].Weight, weight);
                                weight = Math.FusedMultiplyAdd(r, right[control].Weight, weight);
                            }
                            product[k] = new(point, weight);
                        }
                        level[i] = product;
                    }
                }
                return level[0];
            }

            static bool IsOrthogonal(DropControl[] gap, DropControl[] tangent)
            {
                if (ScaledNumerators(tangent) is not { } directions)
                    return false;
                var blend = new double[Math.Min(gap.Length, directions.Length)];
                return HasZeroDotPolynomial(gap, directions, blend);
            }
        }

        private static DropControl[] EdgeTangent(DropControl[] edge)
        {
            var derivative = new DropControl[edge.Length - 1];
            for (var i = 0; i < derivative.Length; i++)
                derivative[i] = new(edge[i + 1].Numerator.Subtract(edge[i].Numerator), edge[i + 1].Weight - edge[i].Weight);
            return Difference(derivative, edge);
        }

        private static DropControl[] Difference(DropControl[] first, DropControl[] second)
        {
            var coefficients = new DropControl[first.Length + second.Length - 1];
            var blend = new double[Math.Min(first.Length, second.Length)];
            for (var i = 0; i < coefficients.Length; i++)
            {
                var start = SplineControlNet.FillProductWeights(first.Length - 1, second.Length - 1, i, blend, out var count);
                for (var k = 0; k < count; k++)
                {
                    var left = first[start + k];
                    var right = second[i - start - k];
                    var difference = left.Numerator.Scale(right.Weight).Subtract(right.Numerator.Scale(left.Weight));
                    var coefficient = coefficients[i];
                    coefficients[i] = new(coefficient.Numerator.Add(difference.Scale(blend[k])),
                        Math.FusedMultiplyAdd(blend[k], left.Weight * right.Weight, coefficient.Weight));
                }
            }
            return coefficients;
        }

        private static Vector3d[]? ScaledNumerators(DropControl[] controls)
        {
            var magnitude = controls.Max(value => value.Numerator.MaximumMagnitude);
            if (!(magnitude > 0))
                return null;
            return controls.Select(value => value.Numerator.Divide(magnitude)).ToArray();
        }

        private static (double Value, double Weight) DotCoefficient(DropControl[] gap, Vector3d[] tangent, int index,
            Span<double> blend)
        {
            var start = SplineControlNet.FillProductWeights(gap.Length - 1, tangent.Length - 1, index, blend, out var count);
            var value = 0d;
            var weight = 0d;
            for (var k = 0; k < count; k++)
            {
                var offset = gap[start + k];
                value = Math.FusedMultiplyAdd(blend[k], offset.Numerator.Dot(tangent[index - start - k]), value);
                // Scale zero tests by the positive gap denominator so tiny
                // rational weights cannot hide a nonzero coefficient.
                weight = Math.FusedMultiplyAdd(blend[k], offset.Weight, weight);
            }
            return (value, weight);
        }

        private static bool HasZeroDotPolynomial(DropControl[] gap, Vector3d[] directions, Span<double> blend,
            double roundoff = NormalSpanRoundoff)
        {
            for (var i = 0; i < gap.Length + directions.Length - 1; i++)
            {
                var (value, weight) = DotCoefficient(gap, directions, i, blend);
                if (!(weight > 0 && Math.Abs(value) <= roundoff * weight))
                    return false;
            }
            return true;
        }

        private static Bounds3d ControlBounds(BSplineCurve curve)
        {
            var box = Bounds3d.Empty;
            foreach (var point in curve.ControlPoints)
                box = box.Include(point);
            return box;
        }
    }
}
