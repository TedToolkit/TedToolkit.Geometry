// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/implicit.rs::off_surface_bound and the curved strip net restriction.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool IsWithinStripSupport(Bounds2d rectangle, ISurface3d support, double deviation, double tolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var reach = ((Interval)tolerance).TightSubtract(deviation).Low;
        if (!(reach >= 0 && double.IsFinite(reach)) ||
            !CanCut(KnotsU, DegreeU, rectangle.U) || !CanCut(KnotsV, DegreeV, rectangle.V))
            return false;
        if (support is PlanarSurface3d plane)
        {
            var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            var length = normal.ScaledLength();
            if (!(length.Low > 0 && length.IsFinite))
                return false;
            var controls = CertifiedSplinePieceBounds.ReadControls(ControlPoints, Weights, out var scale);
            var clipped = CertifiedSplinePieceBounds.ClipSurface(controls, KnotsU, KnotsV, DegreeU, DegreeV, rectangle);
            var origin = new RoundedVector3d(plane.Origin);
            foreach (var control in clipped)
            {
                if (!(control.Weight.Low > 0))
                    return false;
                var delta = new RoundedVector3d(control.X, control.Y, control.Z) * scale - origin * control.Weight;
                var distance = delta.Dot(normal).TightDivide(control.Weight).TightDivide(length);
                if (!distance.IsFinite || distance.Magnitude > reach)
                    return false;
            }
            return clipped.Length != 0;
        }
        if (!AnalyticImplicitSupport.TryRead(support, out var equation) ||
            equation.Kind is not (AnalyticImplicitKind.Cone or AnalyticImplicitKind.Cylinder) ||
            DegreeU > ProjectedBoundDegree || DegreeV > ProjectedBoundDegree)
            return false;
        return ProveRadialStrip(rectangle, equation, reach, cancellationToken);

        static bool CanCut(ReadOnlySpan<double> knots, int degree, ParameterInterval range) =>
            knots[degree] < knots[degree + 1] && knots[^(degree + 2)] < knots[^(degree + 1)] &&
            CertifiedSplinePieceBounds.CanClip(knots, degree, range) &&
            IsContinuousDomain(knots, degree, range.Min, range.Max);
    }

    private bool ProveRadialStrip(Bounds2d rectangle, AnalyticImplicitSupport equation, double reach,
        CancellationToken cancellationToken)
    {
        var spansU = ReadSpans(KnotsU, DegreeU, rectangle.U);
        var spansV = ReadSpans(KnotsV, DegreeV, rectangle.V);
        if (spansU.Length == 0 || spansV.Length == 0 || (long)spansU.Length * spansV.Length > ProjectedBoundCellLimit)
            return false;
        var axis = new RoundedVector3d(equation.Frame.ZAxis);
        var length = axis.ScaledLength();
        if (!(length.Low > 0 && length.IsFinite))
            return false;
        axis /= length;
        var product = new SquareBernsteinGrid(DegreeU, DegreeV);
        var origin = new RoundedVector3d(equation.Frame.Origin);
        foreach (var (u, spanU) in spansU)
        foreach (var (v, spanV) in spansV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var controls = ReadRadialProofCell(origin, u, spanU, v, spanV);
            if (!IsRadialCellWithin(controls, product, axis, equation.Radius, equation.Slope, reach))
                return false;
        }
        return true;
    }

    private ProofControl[] ReadRadialProofCell(RoundedVector3d origin, ParameterInterval u, int spanU,
        ParameterInterval v, int spanV)
    {
        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var controls = new ProofControl[countU * countV];
        for (var i = 0; i < countU; i++)
        for (var j = 0; j < countV; j++)
        {
            var at = (firstU + i) * ControlPointCountV + firstV + j;
            var weight = Weights.IsEmpty ? 1 : Weights[at];
            controls[i * countV + j] = new((new RoundedVector3d(ControlPoints[at]) - origin) * weight, weight);
        }
        controls = ExtractAxis(controls, countU, countV, firstU, KnotsU, u.Min, u.Max, alongU: true);
        return ExtractAxis(controls, countU, countV, firstV, KnotsV, v.Min, v.Max, alongU: false);
    }

    private static bool IsRadialCellWithin(ProofControl[] controls, SquareBernsteinGrid product, RoundedVector3d axis,
        double radius, double slope, double reach)
    {
        var x = new Interval[controls.Length];
        var y = new Interval[controls.Length];
        var z = new Interval[controls.Length];
        var radii = new Interval[controls.Length];
        var minimumWeight = double.PositiveInfinity;
        var radiusHull = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        for (var i = 0; i < controls.Length; i++)
        {
            var (p, w) = controls[i];
            if (!(w.Low > 0 && w.IsFinite && p.IsFinite))
                return false;
            var radial = axis.Cross(p);
            (x[i], y[i], z[i]) = (radial.X, radial.Y, radial.Z);
            radii[i] = w.TightMultiply(radius).TightAdd(p.Dot(axis).TightMultiply(slope));
            radiusHull = radiusHull.Hull(radii[i].TightDivide(w));
            minimumWeight = Math.Min(minimumWeight, w.Low);
        }
        var xx = product.Square(x);
        var yy = product.Square(y);
        var zz = product.Square(z);
        var rr = product.Square(radii);
        var largest = 0d;
        for (var i = 0; i < rr.Length; i++)
        {
            var f = xx[i].TightAdd(yy[i]).TightAdd(zz[i]).TightSubtract(rr[i]);
            if (!f.IsFinite)
                return false;
            largest = Math.Max(largest, f.Magnitude);
        }
        // Dividing by a lower bound on |r| bounds |rho - |r||. A cell spanning the apex has no such divisor.
        var residual = ((Interval)largest).TightDivide(((Interval)minimumWeight).TightMultiply(minimumWeight));
        var radiusFloor = Math.Max(0, Math.Max(radiusHull.Low, -radiusHull.High));
        return radiusFloor > 0 && residual.IsFinite && residual.High <= ((Interval)reach).TightMultiply(radiusFloor).Low;
    }
}
