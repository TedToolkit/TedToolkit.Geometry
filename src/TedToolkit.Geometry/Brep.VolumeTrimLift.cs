// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded trim lifts of mass/enclosure.rs to interval Bernstein nets.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct VolumeTrimPiece(ParameterInterval Domain, RoundedSplineControl[] Controls);

    private readonly record struct VolumeSurfaceCell(Bounds2d Domain, RoundedSplineControl[] Controls, bool WeightSubdivision = false);
    private readonly record struct VolumeKnotSpan(int FirstControl, ParameterInterval Domain);
    private readonly record struct MeasureTrim(BrepTrim Trim, VolumeTrimPiece[] Pieces);

    private bool TryReadMeasureBoundary(BrepFace face, bool pairTrims, CancellationToken cancellationToken,
        out List<MeasureTrim[]> loops, out Bounds2d extent)
    {
        loops = [];
        extent = Bounds2d.Empty;
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            if (loop.Vertex.HasValue)
                continue;
            var trims = new MeasureTrim[loop.TrimCount];
            if (trims.Length == 0)
                return false;
            for (var i = 0; i < trims.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (!VolumeTrimLift.TryReadTrim(trim.ParameterCurve, pairTrims, out var pieces))
                    return false;
                trims[i] = new(trim, pieces);
                foreach (var piece in pieces)
                foreach (var control in piece.Controls)
                {
                    // Positive Bézier weights make the projected control hull contain the trim.
                    var u = control.X.TightDivide(control.Weight);
                    var v = control.Y.TightDivide(control.Weight);
                    if (!(u.IsFinite && v.IsFinite))
                        return false;
                    extent = extent.IsInitial ? new(u.Low, v.Low, u.High, v.High)
                        : extent.Include(new(u.Low, v.Low)).Include(new(u.High, v.High));
                }
            }
            loops.Add(trims);
        }
        return loops.Count != 0;
    }

    private sealed class VolumeTrimLift(PlanarSurface3d? plane, VolumeProjection projection, VolumeSurfaceCell[] cells,
        ParameterInterval firstU, ParameterInterval lastU, ParameterInterval firstV, ParameterInterval lastV,
        int degreeU, int degreeV, bool useDenseStrip = false, bool useUnitSides = false)
    {
        private const double ChartMargin = 1d / (1 << 26);
        // SolidCore's nurbs/knots.rs::MAX_DEGREE.
        private const int MaximumEnclosureDegree = 17;
        private const int MaximumWeightSplits = 4096;
        private const int MaximumWeightDepth = 24;
        private const int TrimSubdivisionDepth = 52;
        private const int TrimSubdivisionWork = 4096;
        private readonly bool _denseUStrip = useDenseStrip && IsSingleUStrip(cells);
        private SweepChart[]? _fluxCharts;
        private SweepChart[]? _areaCharts;

        internal bool UsesDenseTrimPartition => _denseUStrip;

        internal static bool TryRead(BrepFace face, Bounds2d extent, VolumeProjection projection, CancellationToken cancellationToken,
            [NotNullWhen(true)] out VolumeTrimLift? patch, bool forVolumeSign = false, bool alongCapAxis = false)
        {
            patch = null;
            if (face.Plane is { } support)
            {
                var domain = face.Surface.ActiveSurfaceBounds;
                var u = Extend(domain.U, extent.U, first: true, last: true);
                var v = Extend(domain.V, extent.V, first: true, last: true);
                patch = new(support, projection, [], u, u, v, v, 1, 1);
                return true;
            }
            var surface = face.NurbsForm;
            if (!TryReadSpans(surface.KnotsU, surface.DegreeU, out var spansU, out var bezierU) ||
                !TryReadSpans(surface.KnotsV, surface.DegreeV, out var spansV, out var bezierV))
                return false;
            var weights = surface.Weights;
            var points = surface.ControlPoints;
            var minimum = 1d;
            var maximum = 1d;
            if (!weights.IsEmpty)
            {
                minimum = double.PositiveInfinity;
                maximum = 0;
                foreach (var weight in weights)
                {
                    minimum = Math.Min(minimum, weight);
                    maximum = Math.Max(maximum, weight);
                }
            }
            if (!(minimum > 0 && double.IsFinite(maximum)))
                return false;
            var weightExponent = Math.ILogB(maximum);
            var gauge = Math.ScaleB(1, weightExponent);
            var minimumWeight = ScaledWeight(minimum, weightExponent, gauge);
            var maximumWeight = ScaledWeight(maximum, weightExponent, gauge);
            // On the expanded chart, the total absolute Bernstein basis is at
            // most (1 + 2 margin)^(p + q). Its excess bounds the negative terms.
            Interval growth = 1;
            for (var i = 0; i < surface.DegreeU + surface.DegreeV; i++)
                growth = growth.TightMultiply(((Interval)1).TightAdd(2 * ChartMargin));
            var negativeBasis = growth.TightSubtract(1).TightDivide(2);
            var originalWeightsPositive = ProvesPositive(minimumWeight, maximumWeight, negativeBasis);

            var projected = new RoundedSplineControl[points.Length];
            for (var i = 0; i < projected.Length; i++)
                projected[i] = Homogeneous(projection.Point(points[i]), weights.IsEmpty ? 1 : ScaledWeight(weights[i], weightExponent, gauge));
            var cells = new List<VolumeSurfaceCell>();
            var remainingSplits = MaximumWeightSplits;
            var countU = surface.DegreeU + 1;
            var countV = surface.DegreeV + 1;
            for (var row = 0; row < spansU.Count; row++)
            for (var column = 0; column < spansV.Count; column++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (firstControlU, sourceU) = spansU[row];
                var (firstControlV, sourceV) = spansV[column];
                var u = Extend(sourceU, extent.U, row == 0, row == spansU.Count - 1);
                var v = Extend(sourceV, extent.V, column == 0, column == spansV.Count - 1);
                var net = new RoundedSplineControl[countU * countV];
                for (var i = 0; i < countU; i++)
                    projected.AsSpan((firstControlU + i) * surface.ControlPointCountV + firstControlV, countV)
                        .CopyTo(net.AsSpan(i * countV, countV));
                if (!bezierU || u != sourceU)
                    net = BSplineSurface.ExtractAxis(net, countU, countV, firstControlU, surface.KnotsU, u.Min, u.Max, alongU: true);
                if (!bezierV || v != sourceV)
                    net = BSplineSurface.ExtractAxis(net, countU, countV, firstControlV, surface.KnotsV, v.Min, v.Max, alongU: false);
                var domain = new Bounds2d(u, v);
                if (originalWeightsPositive && u == sourceU && v == sourceV)
                    cells.Add(new(domain, net));
                else if (!AppendPositiveCells(net, domain, 0))
                    return false;
            }
            var firstU = cells[0].Domain.U;
            var firstV = cells[0].Domain.V;
            var lastU = cells[^1].Domain.U;
            var lastV = cells[^1].Domain.V;
            // The narrowest patch incident to each outer edge has the smallest rounding allowance.
            foreach (var cell in cells)
            {
                var (u, v) = (cell.Domain.U, cell.Domain.V);
                if (u.Min == firstU.Min && u.Max < firstU.Max)
                    firstU = u;
                if (v.Min == firstV.Min && v.Max < firstV.Max)
                    firstV = v;
                if (u.Max == lastU.Max && u.Min > lastU.Min)
                    lastU = u;
                if (v.Max == lastV.Max && v.Min > lastV.Min)
                    lastV = v;
            }
            var denseRound = forVolumeSign && face.ProceduralBlend?.Definition is CircularRoundSurface3d &&
                surface is { DegreeU: 3, DegreeV: 2 } &&
                (cells.Count >= TrimSubdivisionWork || cells.Count >= TrimSubdivisionWork / 8 && HasPlaneToRuledSplineRound(face));
            var denseChamfer = forVolumeSign && cells.Count >= TrimSubdivisionWork / 2 && surface is { DegreeU: 3, DegreeV: 1 } &&
                face.ProceduralBlend is
                {
                    HasVerifiedSplineForm: true,
                    Definition: ChamferSurface3d { First.Surface: PlanarSurface3d, Second.Surface: BSplineSurface { DegreeV: 1 } },
                };
            // Dense certified ruled chamfers need the same shared trim partition for flux and lifted traces.
            patch = new(null, projection, cells.ToArray(), firstU, lastU, firstV, lastV, surface.DegreeU, surface.DegreeV,
                denseRound || denseChamfer, forVolumeSign && alongCapAxis &&
                cells.Count is >= TrimSubdivisionWork / TrimSubdivisionDepth and <= TrimSubdivisionWork);
            return true;

            bool AppendPositiveCells(RoundedSplineControl[] net, Bounds2d domain, int depth)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var range = net[0].Weight;
                foreach (var control in net.AsSpan(1))
                    range = range.Hull(control.Weight);
                if (!range.IsFinite)
                    return false;
                if (ProvesPositive(range.Low, range.High, negativeBasis))
                {
                    cells.Add(new(domain, net, WeightSubdivision: depth > 0));
                    return true;
                }
                // Refining a patch cannot narrow the enclosure at an existing corner.
                if (depth == MaximumWeightDepth || remainingSplits == 0 ||
                    net[0].Weight.Low <= 0 || net[countV - 1].Weight.Low <= 0 ||
                    net[^countV].Weight.Low <= 0 || net[^1].Weight.Low <= 0)
                    return false;

                var variationU = 0d;
                var variationV = 0d;
                for (var i = 0; i < countU; i++)
                for (var j = 0; j < countV; j++)
                {
                    var slot = i * countV + j;
                    var weight = net[slot].Weight;
                    if (i + 1 < countU)
                        variationU = Math.Max(variationU, weight.TightSubtract(net[slot + countV].Weight).Magnitude);
                    if (j + 1 < countV)
                        variationV = Math.Max(variationV, weight.TightSubtract(net[slot + 1].Weight).Magnitude);
                }
                var alongU = variationU >= variationV;
                var axis = alongU ? domain.U : domain.V;
                var middle = axis.Midpoint;
                if (!(axis.Min < middle && middle < axis.Max))
                {
                    alongU = !alongU;
                    axis = alongU ? domain.U : domain.V;
                    middle = axis.Midpoint;
                    if (!(axis.Min < middle && middle < axis.Max))
                        return false;
                }
                remainingSplits--;

                // Reparameterize at the representable split point in the physical UV domain.
                // Using the unrounded midpoint for the controls could open a gap between cells.
                var count = alongU ? countU : countV;
                Span<double> knots = stackalloc double[2 * count];
                knots[..count].Fill(axis.Min);
                knots[count..].Fill(axis.Max);
                var lower = BSplineSurface.ExtractAxis(net, countU, countV, 0, knots, axis.Min, middle, alongU);
                var upper = BSplineSurface.ExtractAxis(net, countU, countV, 0, knots, middle, axis.Max, alongU);
                return AppendPositiveCells(lower, alongU ? domain.WithU(new(axis.Min, middle)) : domain.WithV(new(axis.Min, middle)), depth + 1) &&
                    AppendPositiveCells(upper, alongU ? domain.WithU(new(middle, axis.Max)) : domain.WithV(new(middle, axis.Max)), depth + 1);
            }
        }

        private static bool ProvesPositive(Interval minimum, Interval maximum, Interval negativeBasis) =>
            minimum.TightSubtract(negativeBasis.TightMultiply(maximum.TightSubtract(minimum))).Low > 0;

        private static ParameterInterval Extend(ParameterInterval span, ParameterInterval extent, bool first, bool last)
        {
            // Use the trim hull only on the outer knot spans. Internal knots still partition the same pieces.
            var min = first && extent.Min < span.Min &&
                ((Interval)extent.Min).TightSubtract(span.Min).TightDivide(Width(span)).Low < -ChartMargin
                ? extent.Min : span.Min;
            var max = last && extent.Max > span.Max &&
                ((Interval)extent.Max).TightSubtract(span.Min).TightDivide(Width(span)).High > 1 + ChartMargin
                ? extent.Max : span.Max;
            return new(min, max);
        }

        private static Interval ScaledWeight(double weight, int exponent, double gauge)
        {
            var scaled = Math.ScaleB(weight, -exponent);
            return Math.ScaleB(scaled, exponent) == weight ? scaled : ((Interval)weight).TightDivide(gauge);
        }

        internal ProjectedFaceFlux BoundProjectedFlux(CancellationToken cancellationToken)
        {
            // The fast sweep-frame test expands the entire flux polynomial.
            // High-order charts use the partials-based integration instead.
            if (degreeU > 3 || degreeV > 3)
                return new(default, new(0, double.PositiveInfinity));
            var domain = new Bounds2d(firstU.Min, firstV.Min, lastU.Max, lastV.Max);
            if (plane is { } support)
            {
                var start = projection.Point(support.Origin);
                var u = projection.Direction(support.AxisU);
                var v = projection.Direction(support.AxisV);
                RoundedSplineControl[] net = [At(domain.Min.X, domain.Min.Y), At(domain.Min.X, domain.Max.Y),
                    At(domain.Max.X, domain.Min.Y), At(domain.Max.X, domain.Max.Y)];
                return BoundSingleCell(net);

                RoundedSplineControl At(double a, double b) => Homogeneous(start + u * a + v * b, 1);
            }
            if (cells.Length == 1)
                return BoundSingleCell(cells[0].Controls);

            // Use one level so the Green integrals on interior knot lines cancel.
            var heightRange = cells[0].Controls[0].Project().Z;
            foreach (var cell in cells)
                foreach (var control in cell.Controls)
                    heightRange = heightRange.Hull(control.Project().Z);
            var level = double.Lerp(heightRange.Low, heightRange.High, .5);
            if (!(heightRange.IsFinite && Math.Abs(level) > 4 * (heightRange.High - heightRange.Low)))
                level = 0;
            Interval density = 0;
            foreach (var cell in cells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (_, error) = BSplineSurface.BoundProjectedVolumeFlux(cell.Controls, degreeU, degreeV, ChartMargin, level);
                if (!error.IsFinite)
                    return new(level, new(0, double.PositiveInfinity));
                var jacobian = Width(cell.Domain.U).TightMultiply(Width(cell.Domain.V));
                var cellDensity = error.TightDivide(jacobian);
                if (!cellDensity.IsFinite)
                    return new(level, new(0, double.PositiveInfinity));
                density = Math.Max(density.High, cellDensity.High);
            }
            return new(level, density.TightMultiply(Width(domain.V)).TightMultiply(1 + 2 * ChartMargin));

            ProjectedFaceFlux BoundSingleCell(RoundedSplineControl[] net)
            {
                // Sweeping each trim to the bottom of the chart integrates at
                // most this density times the trim's total variation in U.
                var (height, error) = BSplineSurface.BoundProjectedVolumeFlux(net, degreeU, degreeV, ChartMargin);
                return new(height, error.TightMultiply(1 + 2 * ChartMargin).TightDivide(Width(domain.U)));
            }
        }

        internal bool AddFluxSweeps(RoundedSplineControl[] uv, int sign, VolumeFluxWork work, CancellationToken cancellationToken) =>
            AddSweeps(uv, sign, area: false, work.Powers, work.Add, cancellationToken, monotoneClipping: work.SignOnly);

        internal bool AddAreaSweeps(RoundedSplineControl[] uv, int sign, Func<SurfaceTrimSweep, bool> add,
            CancellationToken cancellationToken) => AddSweeps(uv, sign, area: true, default, add, cancellationToken);

        private bool AddSweeps(RoundedSplineControl[] uv, int sign, bool area, BrepMomentPowers powers, Func<SurfaceTrimSweep, bool> add,
            CancellationToken cancellationToken, bool monotoneClipping = false)
        {
            if (!ContainsProjectedTrim(uv))
                return false;
            // A positive weight hull bounds U at every trim parameter.
            // A Green sweep makes no contribution outside the cell's U range.
            var trimU = _denseUStrip ? ReadUHull(uv) : default;
            if (_denseUStrip && trimU.Low == trimU.High)
                return true;
            var charts = area ? _areaCharts ??= ReadSweepCharts(area, powers, cancellationToken)
                : _fluxCharts ??= ReadSweepCharts(area, powers, cancellationToken);
            var relevant = _denseUStrip ? FindSweepCharts(charts, trimU) : charts.AsSpan();
            // A complete horizontal unit side crosses every cell's U range.
            // Reparameterize each clipped integral from 0 to 1 on that cell.
            // Its local upper V limit is 1 everywhere for the top edge, 0
            // everywhere for the bottom edge. This preserves the signed
            // integral and avoids refining a long extrapolated trim per cell.
            var wholeSide = useUnitSides && monotoneClipping && !area && !_denseUStrip &&
                firstU.Min == 0 && firstV.Min == 0 && lastU.Max == 1 && lastV.Max == 1 &&
                uv is [var a, var b] && a.Weight == 1 && b.Weight == 1 && a.X == 0 && b.X == 1 &&
                a.Y == b.Y && (a.Y == 0 || a.Y == 1);
            foreach (var chart in relevant)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (field, domain) = chart;
                var widthU = Width(domain.U);
                var widthV = Width(domain.V);
                var converted = wholeSide ? uv : Array.ConvertAll(uv, c => new RoundedSplineControl(
                    Normalize(c.X, c.Weight, domain.Min.X, widthU), Normalize(c.Y, c.Weight, domain.Min.Y, widthV), 0, c.Weight));
                var u = new Interval(domain.Min.X == firstU.Min ? -ChartMargin : 0, domain.Max.X == lastU.Max ? 1 + ChartMargin : 1);
                var v = new Interval(domain.Min.Y == firstV.Min ? -ChartMargin : 0, domain.Max.Y == lastV.Max ? 1 + ChartMargin : 1);
                if (!add(new(field, CurveTaylorSpan.OnUnitInterval(converted), u, v, sign, monotoneClipping)))
                    return false;
            }
            return true;
        }

        private ReadOnlySpan<SweepChart> FindSweepCharts(SweepChart[] charts, Interval trimU)
        {
            // Dense strips have ordered, disjoint U intervals. The first and
            // last actual cells can also own a short chart continuation.
            var lo = 0;
            var hi = charts.Length;
            while (lo < hi)
            {
                var mid = lo + (hi - lo) / 2;
                var end = charts[mid].Domain.U.Max;
                if (end != lastU.Max && end <= trimU.Low)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            var first = lo;
            hi = charts.Length;
            while (lo < hi)
            {
                var mid = lo + (hi - lo) / 2;
                var start = charts[mid].Domain.U.Min;
                if (start == firstU.Min || start < trimU.High)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            return charts.AsSpan(first, lo - first);
        }

        private SweepChart[] ReadSweepCharts(bool area, BrepMomentPowers powers, CancellationToken cancellationToken)
        {
            var sources = cells;
            if (plane is { } support)
            {
                var start = projection.Point(support.Origin);
                var u = projection.Direction(support.AxisU);
                var v = projection.Direction(support.AxisV);
                var bounds = new Bounds2d(firstU.Min, firstV.Min, lastU.Max, lastV.Max);
                sources = [new(bounds, [At(bounds.Min.X, bounds.Min.Y), At(bounds.Min.X, bounds.Max.Y),
                    At(bounds.Max.X, bounds.Min.Y), At(bounds.Max.X, bounds.Max.Y)])];

                RoundedSplineControl At(double a, double b) => Homogeneous(start + u * a + v * b, 1);
            }
            var charts = new List<SweepChart>();
            foreach (var cell in sources)
            {
                cancellationToken.ThrowIfCancellationRequested();
                double? margin = cell.WeightSubdivision ? ChartMargin : null;
                BSplineSurface.ISurfaceSweepField field = degreeU > 3 || degreeV > 3
                    ? new BSplineSurface.SweepPartialsField(cell.Controls, degreeU, degreeV, area, powers)
                    : area ? new BSplineSurface.AreaSweepField(cell.Controls, degreeU, degreeV, margin)
                        : new BSplineSurface.ProjectedFluxField(cell.Controls, degreeU, degreeV, powers, margin);
                if (!field.IsZero)
                    charts.Add(new(field, cell.Domain));
            }
            return charts.ToArray();
        }

        private readonly record struct SweepChart(BSplineSurface.ISurfaceSweepField Field, Bounds2d Domain);

        internal bool ContainsProjectedTrim(RoundedSplineControl[] uv)
        {
            foreach (var control in uv)
                if (!InsideOuterSpan(control.X, control.Weight, firstU, lastU) ||
                    !InsideOuterSpan(control.Y, control.Weight, firstV, lastV))
                    return false;
            return true;
        }

        private static bool InsideOuterSpan(Interval coordinate, Interval weight, ParameterInterval first, ParameterInterval last) =>
            Normalize(coordinate, weight, first.Min, Width(first)).TightDivide(weight).Low >= -ChartMargin &&
            Normalize(coordinate, weight, last.Min, Width(last)).TightDivide(weight).High <= 1 + ChartMargin;

        internal static bool TryReadTrim(ICurve3d? curve, bool pairTrims, [NotNullWhen(true)] out VolumeTrimPiece[]? trim)
        {
            trim = null;
            if (curve is NormalizedCurveSpan span && BrepCurveGeometry.ReadUnitBezierSpan(span) is { } unit)
                curve = unit;
            if (curve is null || !TryReadTrimNets(curve, out var pieces))
                return false;
            if (!pairTrims)
            {
                // Area integrates each Bézier piece on its own parameter interval.
                trim = [.. pieces.Select(controls => new VolumeTrimPiece(new(0, 1), controls))];
                return true;
            }
            var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (pieces.Count == 1)
            {
                trim = [new(domain, pieces[0])];
                return true;
            }

            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            ReadOnlySpan<double> knots = curve switch
            {
                BSplineCurve spline => spline.Knots,
                BSplineCurve2d spline => spline.Knots,
                HomogeneousBSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve2d spline => spline.Knots,
                _ => default,
            };
            var bounds = new List<double> { domain.Min };
            foreach (var knot in knots)
                if (knot > bounds[^1] && knot < domain.Max)
                    bounds.Add(knot);
            bounds.Add(domain.Max);
            if (bounds.Count != pieces.Count + 1)
                return false;
            trim = new VolumeTrimPiece[pieces.Count];
            for (var i = 0; i < trim.Length; i++)
                trim[i] = new(new(bounds[i], bounds[i + 1]), pieces[i]);
            return true;
        }

        private static bool TryReadTrimNets(ICurve3d? curve, [NotNullWhen(true)] out List<RoundedSplineControl[]>? pieces)
        {
            pieces = null;
            if (curve is null || !(curve.DomainStart < curve.DomainEnd) ||
                !CertifiedCurveSegments.TryRead(curve, new(curve.DomainStart, curve.DomainEnd), reversed: false, 0, out var nets))
                return false;
            foreach (var piece in nets)
            {
                if (piece.Length is < 2 or > MaximumEnclosureDegree + 1 ||
                    piece.Any(control => !(control.Weight.Low > 0 && control.Weight.IsFinite)))
                    return false;
                var scale = Math.ScaleB(1, Math.ILogB(piece.Max(control => control.Weight.High)));
                if (scale != 1)
                    for (var i = 0; i < piece.Length; i++)
                    {
                        var control = piece[i];
                        piece[i] = new(control.X.TightDivide(scale), control.Y.TightDivide(scale),
                            control.Z.TightDivide(scale), control.Weight.TightDivide(scale));
                    }
            }
            pieces = nets;
            return true;
        }

        internal bool TryLiftPieces(VolumeTrimPiece piece, List<VolumeEdgePiece> traces, CancellationToken cancellationToken)
        {
            if (plane is { } support)
            {
                var start = projection.Point(support.Origin);
                var u = projection.Direction(support.AxisU);
                var v = projection.Direction(support.AxisV);
                var lifted = new RoundedSplineControl[piece.Controls.Length];
                for (var i = 0; i < lifted.Length; i++)
                {
                    var control = piece.Controls[i];
                    var point = start * control.Weight + u * control.X + v * control.Y;
                    lifted[i] = new(point.X, point.Y, point.Z, control.Weight);
                }
                if (!ProjectedVolumeTrace.TryCreate(lifted, out var trace))
                    return false;
                traces.Add(new(piece.Domain, trace));
                return true;
            }
            if (cells.Length > 1 && !ContainsProjectedTrim(piece.Controls))
                return false;
            // Knot crossings need only a bounded bracket. Every patch that can
            // apply inside it must admit continuation over the whole bracket.
            if (_denseUStrip)
                return TryLiftStripPieces(piece, traces, cancellationToken);
            if (useUnitSides && TryLiftUnitSide(piece, traces, cancellationToken))
                return true;
            var remaining = TrimSubdivisionWork;
            return Append(piece, TrimSubdivisionDepth);

            bool Append(VolumeTrimPiece fragment, int depth)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--remaining < 0)
                    return false;
                if (TryGetTrace(fragment.Controls, out var trace))
                {
                    traces.Add(new(fragment.Domain, trace));
                    return true;
                }
                var domain = fragment.Domain;
                var middle = double.Lerp(domain.Min, domain.Max, .5);
                if (cells.Length == 1 || depth == 0 || !(domain.Min < middle && middle < domain.Max))
                    return false;
                var left = new ParameterInterval(domain.Min, middle);
                var right = new ParameterInterval(middle, domain.Max);
                return Append(new(left, RestrictVolumeBezier(fragment.Controls, domain, left)), depth - 1) &&
                    Append(new(right, RestrictVolumeBezier(fragment.Controls, domain, right)), depth - 1);
            }
        }

        // A whole unit side uses the surface parameter itself as the edge
        // parameter. Each incident Bezier cell already contains the exact
        // restriction to that side. Retain its knot interval so the adjacent
        // face's trace is paired on the same clock. Trim reversal is applied
        // by the boundary walk, independently of the pcurve's direction.
        private bool TryLiftUnitSide(VolumeTrimPiece piece, List<VolumeEdgePiece> traces, CancellationToken token)
        {
            if (piece.Domain != new ParameterInterval(0, 1) || piece.Controls is not [var a, var b] ||
                a.Weight != 1 || b.Weight != 1 || firstU.Min != 0 || firstV.Min != 0 || lastU.Max != 1 || lastV.Max != 1)
                return false;
            var alongU = a.X == 0 && b.X == 1 && a.Y == b.Y;
            if (!alongU && !(a.Y == 0 && b.Y == 1 && a.X == b.X))
                return false;
            var fixedValue = alongU ? a.Y : a.X;
            if (fixedValue != 0 && fixedValue != 1)
                return false;

            var near = fixedValue == 0;
            var stride = alongU ? degreeV + 1 : 1;
            var start = near ? 0 : alongU ? degreeV : degreeU * (degreeV + 1);
            var found = new List<VolumeEdgePiece>();
            var next = 0d;
            foreach (var cell in cells)
            {
                token.ThrowIfCancellationRequested();
                var across = alongU ? cell.Domain.V : cell.Domain.U;
                if (near ? across.Min != 0 : across.Max != 1)
                    continue;
                var span = alongU ? cell.Domain.U : cell.Domain.V;
                if (cell.WeightSubdivision || span.Min != next || !(span.Max > span.Min))
                    return false;
                var net = new RoundedSplineControl[(alongU ? degreeU : degreeV) + 1];
                for (var i = 0; i < net.Length; i++)
                    net[i] = cell.Controls[start + i * stride];
                if (!ProjectedVolumeTrace.TryCreate(net, out var trace))
                    return false;
                found.Add(new(span, trace));
                next = span.Max;
            }
            if (next != 1)
                return false;
            traces.AddRange(found);
            return true;
        }

        private static bool IsSingleUStrip(VolumeSurfaceCell[] patches)
        {
            if (patches.Length < 2)
                return false;
            for (var i = 1; i < patches.Length; i++)
                if (patches[i].Domain.V != patches[0].Domain.V || patches[i - 1].Domain.U.Max != patches[i].Domain.U.Min)
                    return false;
            return true;
        }

        private bool TryLiftStripPieces(VolumeTrimPiece piece, List<VolumeEdgePiece> traces, CancellationToken cancellationToken)
        {
            var original = piece.Controls;
            var range = ReadUHull(original);
            var first = FindUCell(range.Low, includeRightEnd: false);
            var last = Math.Max(first, FindUCell(range.High, includeRightEnd: true));
            // A positive rational trim crosses one knot where its numerator
            // minus knot times weight vanishes. The polynomial degree bounds
            // the number of isolated incidences per knot. Allow a bounded path
            // down the subdivision tree on either side of each incidence.
            var remaining = TrimSubdivisionWork + 2L * TrimSubdivisionDepth * (original.Length - 1) * (last - first);
            return range.IsFinite && Append(piece.Domain, original, first, last, TrimSubdivisionDepth);

            bool Append(ParameterInterval domain, RoundedSplineControl[] uv, int lower, int upper, int depth)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--remaining < 0)
                    return false;
                if (TryGetStripTrace(uv, lower, upper, out var trace))
                {
                    traces.Add(new(domain, trace));
                    return true;
                }
                if (depth == 0)
                    return false;

                // A split near the middle crossed knot avoids traversing a
                // deep binary tree just to isolate one double-precision root.
                // This is a proposal. Only each child's interval hull decides
                // which chart cells it may actually use.
                var middle = domain.Midpoint;
                if (lower < upper)
                {
                    var knot = cells[lower + (upper - lower) / 2].Domain.U.Max;
                    var a = uv[0].Project().X;
                    var b = uv[^1].Project().X;
                    var atStart = double.Lerp(a.Low, a.High, .5);
                    var atEnd = double.Lerp(b.Low, b.High, .5);
                    var fraction = (knot - atStart) / (atEnd - atStart);
                    if (fraction is > 0 and < 1)
                    {
                        var proposed = domain.Evaluate(fraction);
                        // Do not repeatedly cut off roundoff at an endpoint.
                        if (domain.Evaluate(.25) <= proposed && proposed <= domain.Evaluate(.75))
                            middle = proposed;
                    }
                }
                if (!(domain.Min < middle && middle < domain.Max))
                    return false;

                return ReadChild(new(domain.Min, middle)) && ReadChild(new(middle, domain.Max));

                bool ReadChild(ParameterInterval child)
                {
                    // Restrict the original enclosures rather than accumulating
                    // coefficient rounding over successive narrow crossings.
                    var controls = RestrictVolumeBezier(original, piece.Domain, child);
                    var hull = ReadUHull(controls);
                    if (!hull.IsFinite)
                        return false;
                    var start = FindUCell(hull.Low, includeRightEnd: false);
                    var end = Math.Max(start, FindUCell(hull.High, includeRightEnd: true));
                    return Append(child, controls, start, end, depth - 1);
                }
            }
        }

        private bool TryGetStripTrace(RoundedSplineControl[] uv, int first, int last,
            [NotNullWhen(true)] out ProjectedVolumeTrace? trace)
        {
            trace = null;
            // A closed hull wholly inside one cell may meet one of that
            // cell's neighbors at an endpoint. TryReadSpans rejects position
            // breaks, so the contained cell also supplies that endpoint.
            if (first == last)
                return ProjectedVolumeTrace.TryCreate(Lift(uv, cells[first]), out trace);
            if (last != first + 1)
                return false;

            // The trim may switch charts anywhere in this bracket. Compose
            // both adjacent polynomial continuations over the whole bracket
            // in the same homogeneous basis. The union contains their point
            // and derivative coefficients, with positive weights re-proved
            // by TryCreate on the composed net.
            var a = Lift(uv, cells[first], reduceConstantParameters: false, continueAcrossU: true);
            var b = Lift(uv, cells[last], reduceConstantParameters: false, continueAcrossU: true);
            if (a is null || b is null)
                return false;
            for (var i = 0; i < a.Length; i++)
                a[i] = new(a[i].X.Hull(b[i].X), a[i].Y.Hull(b[i].Y), a[i].Z.Hull(b[i].Z), a[i].Weight.Hull(b[i].Weight));
            return ProjectedVolumeTrace.TryCreate(a, out trace, alternatives: true);
        }

        private int FindUCell(double coordinate, bool includeRightEnd)
        {
            var lower = 0;
            var upper = cells.Length - 1;
            while (lower < upper)
            {
                var middle = lower + (upper - lower) / 2;
                var end = cells[middle].Domain.U.Max;
                if (coordinate < end || includeRightEnd && coordinate == end)
                    upper = middle;
                else
                    lower = middle + 1;
            }
            return lower;
        }

        private static Interval ReadUHull(RoundedSplineControl[] controls)
        {
            var hull = controls[0].X.TightDivide(controls[0].Weight);
            foreach (var control in controls.AsSpan(1))
                hull = hull.Hull(control.X.TightDivide(control.Weight));
            return hull;
        }

        private bool TryGetTrace(RoundedSplineControl[] uv, [NotNullWhen(true)] out ProjectedVolumeTrace? trace)
        {
            trace = null;
            if (cells.Length == 1)
                return ProjectedVolumeTrace.TryCreate(Lift(uv, cells[0]), out trace);
            var first = uv[0].Project();
            var u = first.X;
            var v = first.Y;
            foreach (var control in uv.AsSpan(1))
            {
                var point = control.Project();
                u = u.Hull(point.X);
                v = v.Hull(point.Y);
            }
            VolumeSurfaceCell? single = null;
            var multiple = false;
            foreach (var cell in cells)
            {
                if (!Intersects(u, cell.Domain.U, firstU, lastU) || !Intersects(v, cell.Domain.V, firstV, lastV))
                    continue;
                if (single.HasValue)
                {
                    multiple = true;
                    break;
                }
                single = cell;
            }
            if (!multiple)
                return single is { } candidate && ProjectedVolumeTrace.TryCreate(Lift(uv, candidate), out trace);

            RoundedSplineControl[]? union = null;
            foreach (var cell in cells)
            {
                if (!Intersects(u, cell.Domain.U, firstU, lastU) || !Intersects(v, cell.Domain.V, firstV, lastV))
                    continue;
                // All alternatives in a crossing bracket must use the same
                // degree and homogeneous factors before merging their nets.
                var lifted = Lift(uv, cell, reduceConstantParameters: false);
                if (lifted is null)
                    return false;
                if (union is null)
                    union = lifted;
                else
                {
                    for (var i = 0; i < union.Length; i++)
                        union[i] = new(union[i].X.Hull(lifted[i].X), union[i].Y.Hull(lifted[i].Y),
                            union[i].Z.Hull(lifted[i].Z), union[i].Weight.Hull(lifted[i].Weight));
                }
            }
            return ProjectedVolumeTrace.TryCreate(union, out trace, alternatives: true);

            static bool Intersects(Interval range, ParameterInterval span, ParameterInterval first, ParameterInterval last) =>
                (range.High >= span.Min || span.Min == first.Min) && (range.Low <= span.Max || span.Max == last.Max);
        }

        private RoundedSplineControl[]? Lift(RoundedSplineControl[] uv, VolumeSurfaceCell cell, bool reduceConstantParameters = true,
            bool continueAcrossU = false)
        {
            var alongU = Basis(cell.Domain.U, degreeU, useX: true, out var constantU);
            var alongV = Basis(cell.Domain.V, degreeV, useX: false, out var constantV);
            if (alongU is null || alongV is null)
                return null;
            var surface = cell.Controls;
            var countU = degreeU + 1;
            if (constantU is { } u)
            {
                surface = EvaluateAxis(surface, countU, degreeV + 1, u, alongU: true);
                countU = 1;
            }
            if (constantV is { } v)
                surface = EvaluateAxis(surface, countU, degreeV + 1, v, alongU: false);
            var result = BSplineSurface.ComposeLiftControls(surface, alongU, alongV);
            return result.Length == 1 ? [result[0], result[0]] : result;

            Interval[][]? Basis(ParameterInterval span, int degree, bool useX, out double? constant)
            {
                var numerator = new Interval[uv.Length];
                var complement = new Interval[uv.Length];
                var width = Width(span);
                Interval range = default;
                constant = null;
                for (var i = 0; i < uv.Length; i++)
                {
                    var control = uv[i];
                    var coordinate = useX ? control.X : control.Y;
                    numerator[i] = Normalize(coordinate, control.Weight, span.Min, width);
                    var parameter = numerator[i].TightDivide(control.Weight);
                    // For an adjacent pair, bound extrapolation by the cell's
                    // own width before checking composed denominator weights.
                    // Larger brackets are split before composition.
                    if (!Inside(parameter) && !(useX && continueAcrossU && parameter.Low >= -1 && parameter.High <= 2))
                        return null;
                    range = i == 0 ? parameter : range.Hull(parameter);
                    complement[i] = control.Weight.TightSubtract(numerator[i]);
                }
                if (reduceConstantParameters && range.Low == range.High)
                {
                    constant = range.Low;
                    return [[1]];
                }
                return RoundedBernstein.ComposeBasis(numerator, complement, degree);
            }
        }

        private static RoundedSplineControl[] EvaluateAxis(RoundedSplineControl[] controls, int countU, int countV,
            double parameter, bool alongU)
        {
            var count = alongU ? countU : countV;
            var stride = alongU ? countV : 1;
            var result = new RoundedSplineControl[alongU ? countV : countU];
            Span<RoundedSplineControl> row = stackalloc RoundedSplineControl[count];
            for (var line = 0; line < result.Length; line++)
            {
                var first = alongU ? line : line * countV;
                for (var i = 0; i < count; i++)
                    row[i] = controls[first + i * stride];
                for (var size = count - 1; size > 0; size--)
                    for (var i = 0; i < size; i++)
                        row[i] = RoundedSplineControl.Blend(row[i], row[i + 1], parameter, 0, 1);
                result[line] = row[0];
            }
            return result;
        }

        private static Interval Normalize(Interval coordinate, Interval weight, double minimum, Interval width) =>
            coordinate.TightSubtract(weight.TightMultiply(minimum)).TightDivide(width);

        private static bool Inside(Interval normalized) =>
            normalized.Low >= -ChartMargin && normalized.High <= 1 + ChartMargin;

        private static Interval Width(ParameterInterval span) => ((Interval)span.Max).TightSubtract(span.Min);

        private static bool TryReadSpans(ReadOnlySpan<double> knots, int degree, out List<VolumeKnotSpan> spans,
            out bool isBezier)
        {
            spans = [];
            isBezier = false;
            if (degree is < 1 or > MaximumEnclosureDegree)
                return false;
            var first = degree;
            var last = knots.Length - degree - 1;
            var previous = first;
            for (var i = first; i < last; i++)
            {
                if (!(knots[i] < knots[i + 1]))
                    continue;
                // A position break would leave a boundary term between the Green sweeps.
                if (spans.Count > 0 && i - previous > degree)
                    return false;
                spans.Add(new(i - degree, new(knots[i], knots[i + 1])));
                previous = i;
            }
            isBezier = spans.Count == 1 && knots[first] == knots[0] && knots[last] == knots[^1];
            return spans.Count > 0;
        }
    }
}
