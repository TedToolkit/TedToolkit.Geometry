namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryIntersectAffinePlane()
        {
            var scale = Math.Max(1, Math.Max(first.GetControlNetBounds().Size.Length, second.GetControlNetBounds().Size.Length));
            var roundoff = Math.Min(tolerance / 256, 8 * AngularRoundoff * scale);
            return TryReadPlane(second, secondDomain, roundoff, out var plane) &&
                       TraceAffinePlane(first, firstDomain, second, secondDomain, plane, planeFirst: false, scale) ||
                   TryReadPlane(first, firstDomain, roundoff, out plane) &&
                       TraceAffinePlane(second, secondDomain, first, firstDomain, plane, planeFirst: true, scale);
        }

        private static bool TryReadPlane(BSplineSurface spline, Bounds2d domain, double roundoff, out PlanarSurface3d plane)
        {
            plane = null!;
            if (!HasConstantWeights(spline))
                return false;
            var patch = spline.Extract(domain).Reparameterize(UnitSquare);
            var controls = patch.ControlPoints;
            var stride = patch.ControlPointCountV;
            var origin = controls[0];
            var u = controls[(patch.ControlPointCountU - 1) * stride].OffsetFrom(origin);
            var v = controls[stride - 1].OffsetFrom(origin);
            if (!u.TryNormalizeDirection(out var x) || !v.TryNormalizeDirection(out var y) ||
                x.Cross(y).Length <= AngularRoundoff)
                return false;
            var vStations = new double[stride];
            for (var j = 0; j < stride; j++)
                vStations[j] = Greville(patch.KnotsV, j, patch.DegreeV);
            for (var i = 0; i < patch.ControlPointCountU; i++)
            {
                var row = u.Scale(Greville(patch.KnotsU, i, patch.DegreeU));
                for (var j = 0; j < stride; j++)
                    if (controls[i * stride + j].OffsetFrom(origin).Subtract(row.Add(v.Scale(vStations[j]))).Length > roundoff)
                        return false;
            }
            plane = new(origin, u, v);
            return true;
        }

        private bool TraceAffinePlane(BSplineSurface surface, Bounds2d active, BSplineSurface planeSpline, Bounds2d planeDomain,
            PlanarSurface3d plane, bool planeFirst, double scale)
        {
            if (TryTraceRuledPlane(surface, active, plane, planeDomain, planeFirst, scale))
                return true;
            try
            {
                var hit = surface.TracePlaneSection(active, plane, UnitSquare, tolerance / 2);
                if (!hit.CoincidentSurfaceCells.IsEmpty)
                    return false;
                var planes = PlaneKnotCuts(planeSpline.KnotsU, planeDomain.U, alongU: true)
                    .Concat(PlaneKnotCuts(planeSpline.KnotsV, planeDomain.V, alongU: false)).ToArray();
                var pieces = hit.Curves.ToArray();
                var junctions = hit.TopologyIsResolved ? null : SectionJunctions(pieces, Math.Min(1e-8, tolerance / scale / 16));
                var map = new SplineChartMap(planeDomain, false, false, false);
                for (var i = 0; i < pieces.Length; i++)
                {
                    var piece = pieces[i];
                    var source = piece.SurfaceParameters;
                    var cuts = new SortedSet<double>(source.Knots.ToArray());
                    foreach (var cut in planes)
                    foreach (var boundary in piece.PlaneParameters.IntersectPlane(cut, coplanarTolerance: AngularRoundoff))
                    {
                        AddSectionCut(source, cuts, boundary.Parameters.Min);
                        AddSectionCut(source, cuts, boundary.Parameters.Max);
                    }
                    var start = source.DomainStart;
                    IEnumerable<double> ends = junctions is null ? [source.DomainEnd] : junctions[i].Append(source.DomainEnd);
                    foreach (var end in ends)
                    {
                        if (!(end - start > AngularRoundoff * (source.DomainEnd - source.DomainStart)))
                            continue;
                        var fit = new SectionTraceFit(_origin, tolerance);
                        var tangent = true;
                        foreach (var span in SplitAtKnots(cuts.ToArray(), new(start, end)))
                        {
                            FitSpan(fit, span, fraction => ReadAt(span.Evaluate(fraction)));
                            tangent &= IsTangent(ReadAt(span.Evaluate(.25))) && IsTangent(ReadAt(span.Midpoint)) &&
                                IsTangent(ReadAt(span.Evaluate(.75)));
                        }
                        AddFit(fit, tangent ? SplineSectionKind.Tangent : SplineSectionKind.Crossing);
                        start = end;
                    }

                    SectionUvPair ReadAt(double t)
                    {
                        var a = source.Evaluate(t);
                        var b = piece.PlaneParameters.Evaluate(t);
                        return Read(new(a.X, a.Y), new(b.X, b.Y));
                    }
                }
                foreach (var point in hit.Points)
                    AddContact(Read(point.FirstParameters, point.SecondParameters));
                return true;

                SectionUvPair Read(Point2d onSurface, Point2d onPlane)
                {
                    onSurface = active.Clamp(onSurface);
                    onPlane = map.ToInput(UnitSquare.Clamp(onPlane));
                    return planeFirst ? new(onPlane, onSurface) : new(onSurface, onPlane);
                }
            }
            catch (ArithmeticException)
            {
                ResetSectionOutput();
                return false;
            }
        }

        private static Plane3d[] PlaneKnotCuts(ReadOnlySpan<double> knots, ParameterInterval domain, bool alongU)
        {
            var values = new List<Plane3d>();
            foreach (var span in SplitAtKnots(knots, domain))
            {
                if (span.Min == domain.Min)
                    continue;
                var local = (span.Min - domain.Min) / domain.Length;
                values.Add(alongU ? new(new(local, 0, 0), new(1, 0, 0)) : new(new(0, local, 0), new(0, 1, 0)));
            }
            return values.ToArray();
        }
    }
}
