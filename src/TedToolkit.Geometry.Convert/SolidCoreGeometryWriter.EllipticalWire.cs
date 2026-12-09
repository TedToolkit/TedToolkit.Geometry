// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the separate ellipse label and held conic form in solidcore-record/src/brep.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    private static bool HasEllipticalWireForm(BrepRecord record, EdgeRecord edge, EllipseRecord ellipse, int last, double edgeZone)
    {
        if (last != 1 || record.Vertices.Length != 2 || record.Vertices[0].Point == record.Vertices[1].Point ||
            edge.Curve is not HomogeneousSplineCurveRecord { Degree: 2, Controls.Length: 3 } held ||
            !(edge.Start < edge.End && double.IsFinite(edge.End - edge.Start)) ||
            !held.Knots.AsSpan().SequenceEqual([edge.Start, edge.Start, edge.Start, edge.End, edge.End, edge.End]) ||
            held.Controls.Any(control => !(control.Weight >= 1e-12)) ||
            !(ellipse.XRadius > 0 && ellipse.YRadius > 0 && double.IsFinite(ellipse.XRadius) && double.IsFinite(ellipse.YRadius)) ||
            !Frame3d.TryReadOrthonormalAxes(Read(ellipse.Center), ReadVector(ellipse.XAxis), ReadVector(ellipse.YAxis), out var frame) ||
            !HasNativeCylinderFrame(frame))
            return false;

        var curve = BrepConverter.ReadCurve(held);
        const double turnSlack = 1e-9 * Math.PI / 180;
        return HomogeneousBSplineCurve.TryMeasureConicSweep(curve, frame, ellipse.XRadius, ellipse.YRadius, out var sweep) &&
            sweep < Math.Tau - turnSlack && FitsEllipticalWireSupport(held, frame, ellipse.XRadius, ellipse.YRadius, edgeZone);
    }

    private static bool FitsEllipticalWireSupport(HomogeneousSplineCurveRecord held, Frame3d frame,
        double xRadius, double yRadius, double edgeZone)
    {
        var allowance = Math.Min(edgeZone, Math.Min(xRadius, yRadius) / 1024);
        if (!(allowance > 0 && double.IsFinite(allowance)))
            return false;
        var xAxis = new RoundedVector3d(frame.XAxis);
        var yAxis = new RoundedVector3d(frame.YAxis);
        var normal = xAxis.Cross(yAxis);
        var normalSquared = normal.LengthSquared();
        var normalLength = normal.ScaledLength();
        if (!(normalSquared.Low > 0 && normalSquared.IsFinite && normalLength.Low > 0 && normalLength.IsFinite))
            return false;

        // The dual axes give coefficients of the orthogonal projection in the authored frame,
        // even when its stored unit axes have rounding errors in their lengths or dot product.
        var dualX = yAxis.Cross(normal) / normalSquared;
        var dualY = normal.Cross(xAxis) / normalSquared;
        var origin = new RoundedVector3d(frame.Origin);
        Span<EllipseWireControl> controls = stackalloc EllipseWireControl[3];
        var minWeight = double.PositiveInfinity;
        var planeGap = 0d;
        var scale = Math.Max(frame.Origin.MaximumMagnitude, Math.Max(xRadius, yRadius));
        for (var i = 0; i < controls.Length; i++)
        {
            var control = held.Controls[i];
            var weight = (RoundedInterval)control.Weight;
            var numerator = new RoundedVector3d(Read(control.Numerator));
            var delta = numerator - origin * weight;
            var x = delta.Dot(dualX).TightDivide(xRadius);
            var y = delta.Dot(dualY).TightDivide(yRadius);
            var height = delta.Dot(normal).TightDivide(weight).TightDivide(normalLength);
            var point = numerator / weight;
            if (!(x.IsFinite && y.IsFinite && height.IsFinite && point.IsFinite))
                return false;
            controls[i] = new(x, y, weight);
            minWeight = Math.Min(minWeight, control.Weight);
            planeGap = Math.Max(planeGap, height.Magnitude);
            scale = Math.Max(scale, Math.Max(point.X.Magnitude, Math.Max(point.Y.Magnitude, point.Z.Magnitude)));
        }

        // These are the five Bernstein coefficients of X²+Y²−W² for three quadratic controls.
        // With positive weights the maximum bounds the squared radial residual after division by W².
        var a = controls[0];
        var b = controls[1];
        var c = controls[2];
        var middle = Residual(a, c).TightAdd(Residual(b, b).TightMultiply(2)).TightDivide(3);
        var residual = Math.Max(Math.Max(Residual(a, a).Magnitude, Residual(a, b).Magnitude),
            Math.Max(middle.Magnitude, Math.Max(Residual(b, c).Magnitude, Residual(c, c).Magnitude)));
        var radialGap = ((RoundedInterval)residual).TightDivide(minWeight).TightDivide(minWeight);
        // |rho−1| <= |rho²−1|. Map the nearest unit-circle point through the two world semiaxes.
        var worldGain = xAxis.ScaledLength().TightMultiply(xRadius).TightAdd(yAxis.ScaledLength().TightMultiply(yRadius));
        var evaluation = ((RoundedInterval)scale).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32)));
        var total = radialGap.TightMultiply(worldGain).TightAdd(planeGap).TightAdd(evaluation);
        return total.IsFinite && total.High <= allowance;

        static RoundedInterval Residual(EllipseWireControl first, EllipseWireControl second) =>
            first.X.TightMultiply(second.X).TightAdd(first.Y.TightMultiply(second.Y)).TightSubtract(first.Weight.TightMultiply(second.Weight));
    }

    private readonly record struct EllipseWireControl(RoundedInterval X, RoundedInterval Y, RoundedInterval Weight);

    private static NotSupportedException UnsupportedEllipticalWire() =>
        new("Native elliptical wire output requires one proved open arc on its complete held quadratic rational span.");
}
